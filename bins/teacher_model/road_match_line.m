function xy = road_match_line(net, fixes, matches)
% Строим ломаную из проекций GPS и узлов выбранных переходов.
pieces = cell(size(matches,1),1);
for k = 1:size(matches,1)
    state = matches(k,:);
    arc = state(2);
    if arc == 0
        pieces{k} = [NaN NaN];
        continue
    end
    if state(4)
        % В журнале Simulink хранятся дуги и доли. Восстанавливаем ровно
        % те же промежуточные вершины тем же поиском по ориентированному графу.
        [~, via] = road_match_fix(net, fixes, state(1), matches(k-1,:));
        prefix = [net.x(via(:)), net.y(via(:))];
    else
        prefix = [NaN NaN];
    end
    s = net.s(arc);
    point = [net.x(s), net.y(s)] + state(3)*[net.dx(arc), net.dy(arc)];
    pieces{k} = [prefix; point];
end
xy = vertcat(pieces{:});
end
