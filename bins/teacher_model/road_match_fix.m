function [state, via] = road_match_fix(net, fixes, index, previous)
% fixes: время записи, восток, север, скорость, компасный курс, точность.
% state: номер измерения, направленная дуга (0 = вне графа), доля, связь.
% via: промежуточные узлы пути от предыдущей проекции, по порядку.
state = [index, 0, 0, 0];
via = [];
fix = fixes(index,:);
x = net.x(net.s);
y = net.y(net.s);
f = ((fix(2)-x).*net.dx + (fix(3)-y).*net.dy) ./ net.len.^2;
f = max(0, min(1, f));
residual = hypot(x + f.*net.dx - fix(2), y + f.*net.dy - fix(3));
ids = find(residual <= max(10, 2*fix(6)));
if isempty(ids)
    return
end
score = residual(ids);
if fix(4) >= 2 && isfinite(fix(5))
    % Для медленной/стоящей машины курс GPS ненадёжен.
    score = score + 8*(1-cosd(net.heading(ids)-fix(5)));
end
old = previous(2);
if old > 0
    last = fixes(previous(1),:);
    dt = fix(1)-last(1);
    if dt > 0 && dt <= 5
        speed_distance = 0.5*(last(4)+fix(4))*dt;
        budget = 1.6*speed_distance + max(8, fix(6)+last(6));
        remainder = (1-previous(3))*net.len(old);
        [d, parent] = reachable_nodes(net, net.t(old), budget-remainder);
        travel = remainder + d(net.s(ids)) + f(ids).*net.len(ids);
        direct = ids == old & f(ids) >= previous(3);
        travel(direct) = (f(ids(direct))-previous(3))*net.len(old);
        % На стоянке GPS может колебаться назад вдоль той же дуги.
        jitter = ids == old & f(ids) < previous(3) & ...
            (previous(3)-f(ids)).*net.len(ids) <= min(5, fix(6)) & fix(4)<2;
        travel(jitter) = 0;
        f(ids(jitter)) = previous(3);
        feasible = travel <= budget;
        if any(feasible)
            cost = score + 0.5*abs(travel-speed_distance);
            cost(~feasible) = inf;
            [~, k] = min(cost);
            arc = ids(k);
            state = [index, arc, f(arc), 1];
            if nargout > 1 && ~direct(k) && ~jitter(k)
                node = net.s(arc);
                via = node;
                while node ~= net.t(old)
                    node = parent(node);
                    via(end+1) = node; %#ok<AGROW>
                end
                via = fliplr(via);
            end
            return
        end
    end
end
% Первый фикс, пропуск >5 с или недостижимая дорога начинает новый кусок.
[~, k] = min(score);
arc = ids(k);
state = [index, arc, f(arc), 0];
end

function [d, parent] = reachable_nodes(net, start, budget)
% Ограниченный поиск Дейкстры. До дальних частей карты поиск не доходит.
n = numel(net.x);
d = inf(n,1);
parent = zeros(n,1);
if budget < 0
    return
end
d(start) = 0;
frontier = start;
while ~isempty(frontier)
    [~, k] = min(d(frontier));
    u = frontier(k);
    frontier(k) = [];
    for arc = net.first(u):net.first(u+1)-1
        v = net.t(arc);
        candidate = d(u)+net.len(arc);
        if candidate <= budget && candidate < d(v)
            if isinf(d(v))
                frontier(end+1) = v; %#ok<AGROW>
            end
            d(v) = candidate;
            parent(v) = u;
        end
    end
end
end
