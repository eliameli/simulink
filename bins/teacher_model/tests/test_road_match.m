function test_road_match()
% Проверяем переход через угол, запрет обратного движения и разрыв трека.
folder = fileparts(fileparts(mfilename('fullpath')));
addpath(folder, fullfile(folder, '..', 'osm_map'));
r.x = [0;20;20]; r.y = [0;0;20];
r.s = [1;2]; r.t = [2;3];
r.len = [20;20]; r.oneway = [true;true];
net = road_network(r);
fixes = [0 5 0 12 90 3; 2 20 10 12 0 3; 3 10 0 12 270 3; ...
         10 14 0 6 90 3; 11 200 200 0 0 4];
state = zeros(1,4);
matches = zeros(size(fixes,1),4);
for k = 1:size(fixes,1)
    state = road_match_fix(net, fixes, k, state);
    matches(k,:) = state;
end
assert(isequal(matches(:,4), [0;1;0;0;0]));
assert(matches(end,2)==0);
xy = road_match_line(net, fixes, matches);
assert(isequal(xy(2:4,:), [5 0;20 0;20 10]));
assert(all(isnan(xy(5,:))));
% Смена начала ENU и совпадающие координаты карты и измерения.
[e,n] = wgs84_to_enu([50;50], [30;30.001], 100, 50, 30, 100);
assert(e(1)==0 && n(1)==0 && abs(e(2)-71.7)<0.2 && abs(n(2))<0.01);
end
