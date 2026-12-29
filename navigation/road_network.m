function net = road_network(roads)
% Один элемент массива — разрешённое направление движения по ребру.
valid = isfinite(roads.len) & roads.len > 0;
both = valid & ~roads.oneway;
s = [roads.s(valid); roads.t(both)];
t = [roads.t(valid); roads.s(both)];
if isempty(s)
    error('В карте нет автомобильных отрезков положительной длины.');
end
[net.s, order] = sort(s);
net.t = t(order);
net.x = roads.x;
net.y = roads.y;
net.dx = net.x(net.t) - net.x(net.s);
net.dy = net.y(net.t) - net.y(net.s);
net.len = hypot(net.dx, net.dy);
net.heading = atan2d(net.dx, net.dy); % компасный курс от севера
% Дуги, выходящие из узла k, занимают диапазон first(k):first(k+1)-1.
net.first = [1; 1+cumsum(accumarray(net.s, 1, [numel(net.x), 1]))];
end
