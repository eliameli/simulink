function roads = trip_roads(folder,trip,mapFile)
% Locate the start using only the supplied pose and the road geometry.
mapDir = fullfile(fileparts(fileparts(mfilename('fullpath'))),'osm_map');
addpath(mapDir);
pose = trip.pose;
assert(~isempty(pose),'Для RoadTracker добавьте Start.txt с координатами и курсом.');
if nargin<3 || isempty(mapFile)
    maps = dir(fullfile(folder,'*.osm'));
    if isempty(maps)
        maps = [dir(fullfile(mapDir,'*.osm'));dir(fullfile(mapDir,'add','*.osm'))];
        use = false(size(maps));
        for i = 1:numel(maps)
            xml = fileread(fullfile(maps(i).folder,maps(i).name));
            bounds = regexp(xml,'<bounds\s[^>]*>','match','once');
            names = {'minlat','minlon','maxlat','maxlon'};
            limits = nan(1,4);
            for k = 1:4
                val = regexp(bounds,[names{k} '="([^"]+)"'],'tokens','once');
                if ~isempty(val), limits(k) = str2double(val{1}); end
            end
            use(i) = all(pose(1:2)>=limits(1:2) & pose(1:2)<=limits(3:4));
        end
        maps = maps(use);
    end
    assert(numel(maps)==1,'Положите в папку одну карту .osm или задайте её путь.');
    mapFile = fullfile(maps(1).folder,maps(1).name);
end
net = road_network(read_osm_roads(mapFile,pose(1),pose(2),0));
x = net.x(net.s);
y = net.y(net.s);
u = max(0,min(1,-(x.*net.dx+y.*net.dy)./net.len.^2));
e = x + u.*net.dx;
n = y + u.*net.dy;
distance = hypot(e,n);
angle = abs(mod(net.heading-pose(3)+180,360)-180);
score = distance + 0.1*angle;
score(angle>60 | distance>50) = Inf;
[best,arc] = min(score);
assert(isfinite(best),'Нет дороги в пределах 50 м и 60 градусов от старта.');
roads.start = [arc,u(arc)*net.len(arc)];
roads.origin = [e(arc),n(arc)];
roads.data = [x,y,net.dx,net.dy,net.len,net.heading,net.s,net.t, ...
    net.first(net.t),net.first(net.t+1)-1];
roads.map = mapFile;
roads.net = net;
fprintf('Старт на дуге %d, смещение %.2f м, до дороги %.2f м.\n', ...
    arc,roads.start(2),distance(arc));
end
