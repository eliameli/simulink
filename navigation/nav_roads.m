function [roads,trip] = nav_roads(folder,trip,mapFile)
% Locate the start using only the supplied pose and the road geometry.
mapDir = fullfile(fileparts(mfilename('fullpath')),'maps');
pose = trip.pose;
assert(~isempty(pose),'Для RoadTracker добавьте Start.txt с широтой и долготой.');
if nargin<3 || isempty(mapFile)
    maps = dir(fullfile(folder,'*.osm'));
    if isempty(maps)
        maps = dir(fullfile(mapDir,'*.osm'));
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
roads.data = [x,y,net.dx,net.dy,net.len,net.heading,net.s,net.t, ...
    net.first(net.t),net.first(net.t+1)-1];
roads.map = mapFile;
roads.net = net;
radius = 10;
% Intersect each directed segment with a disk centred on the supplied fix.
projection = -(x.*net.dx+y.*net.dy)./net.len;
perp = abs(x.*net.dy-y.*net.dx)./net.len;
half = sqrt(max(0,radius^2-perp.^2));
lo = max(0,projection-half);
hi = min(net.len,projection+half);
arcs = find(perp<=radius & lo<=hi);
assert(~isempty(arcs),'В радиусе 10 м нет проезжей дороги. Проверьте координаты и карту.');

% Score the nearest point and both ends of each feasible interval.
% Keep one best offset per direction so sampling density cannot decide a tie.
steps = 1:10:numel(trip.t);
v = trip.speed(steps);
ds = [0; 0.05*(v(2:end)+v(1:end-1))];
stop = find(cumsum(ds)>=800,1);
if isempty(stop), stop = numel(steps); end
ds = ds(1:stop);
v = v(1:stop);
relative = trip.course(steps(1:stop))-trip.course(1);
candidates = zeros(numel(arcs),5);
for i = 1:numel(arcs)
    arc = arcs(i);
    offsets = unique([lo(arc),max(lo(arc),min(hi(arc),projection(arc))),hi(arc)]);
    heading = mod(net.heading(arc),360);
    if heading>360-1e-8, heading = 0; end
    course = relative + deg2rad(heading);
    best = Inf;
    for offset = offsets
        distance = hypot(perp(arc),offset-projection(arc));
        residual = replayCost(roads.data,[arc offset],v,course,ds);
        score = residual + 0.2*distance;
        if score<best
            best = score;
            candidates(i,:) = [arc offset heading distance score];
        end
    end
end
roads.candidates = sortrows(candidates,[5 4 1]);
best = roads.candidates(1,:);
% Keep alternative offsets visible. Only distinct road choices are ambiguous.
roads.ambiguous = false;
for i = 2:size(roads.candidates,1)
    other = roads.candidates(i,:);
    if other(5)-best(5)>=3, break; end
    if ~sameContinuation(net,best(1),other(1))
        roads.ambiguous = true;
        break
    end
end
if roads.ambiguous
    warning('navigation:uncertainStart', ...
        'Старт неоднозначен. Показан один из вариантов, проверьте candidates.');
end
% A unique candidate can still contradict the measured motion. Remove
% the distance penalty before testing the weighted trajectory mismatch.
roads.motionCost = best(5)-0.2*best(4);
roads.poorFit = sum(ds)>=50 && roads.motionCost>=45;
if roads.poorFit
    warning('navigation:poorStartFit', ...
        'Маршрут плохо согласуется с движением ИМУ. Проверьте старт, карту и крепление телефона.');
end
arc = best(1);
roads.start = best(1:2);
roads.origin = [x(arc),y(arc)] + best(2)/net.len(arc)*[net.dx(arc),net.dy(arc)];
trip.heading = best(3);
trip.course = trip.course-trip.course(1)+deg2rad(trip.heading);
fprintf('В радиусе 10 м найдено дуг: %d. Выбрана %d, курс %.2f°, поправка старта %.2f м.\n', ...
    numel(arcs),arc,trip.heading,best(4));
end

function same = sameContinuation(net,a,b)
same = false;
if abs(mod(net.heading(a)-net.heading(b)+180,360)-180)>1
    return
end
if net.t(b)==net.s(a)
    [a,b] = deal(b,a);
end
node = net.t(a);
if node~=net.s(b) || net.s(a)==net.t(b), return; end
% Exclude the reverse arcs of the two segments, but retain forks and merges.
outgoing = find(net.s==node & net.t~=net.s(a));
incoming = find(net.t==node & net.s~=net.t(b));
same = isequal(outgoing,b) && isequal(incoming,a);
end

function cost = replayCost(data,start,v,course,ds)
road_tracker_step(0,0,0,data,start,[0 0]);
errorSum = 0;
previous = [NaN NaN];
stalled = 0;
for k = 1:numel(v)
    [east,north,arc] = road_tracker_step(v(k),course(k),1,data,start,[0 0]);
    delta = abs(mod(rad2deg(course(k))-data(arc,6)+180,360)-180);
    % The tracker may hold its position for 1.5 s at a junction.
    if isequal(previous,[east north]) && ds(k)>0
        stalled = stalled+1;
    else
        stalled = 0;
    end
    previous = [east north];
    errorSum = errorSum + ds(k)*(min(delta,90)+90*(stalled>15));
end
cost = errorSum/max(1,sum(ds));
end
