function result = run_trip(folder,source,mapFile,engine,forward)
% RUN_TRIP Use the selected trip folder, preferring supplied speed over IMU estimation.
% result = run_trip() or run_trip(folder,'imu',[],'matlab')
if nargin<1 || isempty(folder)
    folder = uigetdir(fullfile(fileparts(mfilename('fullpath')),'data'), ...
                       'Выберите папку поездки');
    if isequal(folder,0), result = []; return; end
end
if nargin<2, source = 'auto'; end
if nargin<3, mapFile = []; end
if nargin<4, engine = 'matlab'; end
if nargin<5, forward = [0 1 0]; end
assert(any(strcmpi(engine,{'matlab','simulink'})),'Доступны matlab и simulink.');
trip = nav_input(folder,source,forward);
fprintf('Старт %.3f с, длительность %.2f с, источник скорости %s.\n', ...
    trip.start,trip.t(end),trip.source);
if strcmp(trip.source,'imu')
    fprintf('Оценка скорости по ИМУ с поиском остановок. Возможен дрейф.\n');
end
result.path_m = trapz(trip.t,trip.speed);
result.arc = [];
if isempty(trip.pose)
    assert(isempty(mapFile) && strcmpi(engine,'matlab'), ...
        'Для карты и Simulink укажите стартовую точку в Start.txt.');
    result.t = trip.t;
    result.east = cumtrapz(trip.t,trip.speed.*sin(trip.course));
    result.north = cumtrapz(trip.t,trip.speed.*cos(trip.course));
    fprintf('Локальная траектория. Начало координат в точке старта, ось Y вперёд.\n');
else
    [roads,trip] = nav_roads(folder,trip,mapFile);
    result.candidates = roads.candidates;
    result.ambiguous = roads.ambiguous;
    result.poorFit = roads.poorFit;
    result.motionCost = roads.motionCost;
    result.origin = roads.origin;
    result.map = roads.map;
    result.start = roads.start;
    if strcmpi(engine,'simulink')
        result.out = simulateTrip(trip,roads);
        east = result.out.get('roadEastLog');
        north = result.out.get('roadNorthLog');
        arc = result.out.get('roadArcLog');
        assert(isequal(east.Time,north.Time,arc.Time),'Разные шкалы времени журналов.');
        result.t = east.Time(:);
        result.east = east.Data(:);
        result.north = north.Data(:);
        result.arc = arc.Data(:);
    else
        steps = 1:10:numel(trip.t);
        result.t = trip.t(steps);
        trace = zeros(numel(steps),3);
        road_tracker_step(0,0,0,roads.data,roads.start,[0 0]);
        for k = 1:numel(steps)
            j = steps(k);
            [trace(k,1),trace(k,2),trace(k,3)] = road_tracker_step( ...
                trip.speed(j),trip.course(j),1,roads.data,roads.start,[0 0]);
        end
        result.east = trace(:,1);
        result.north = trace(:,2);
        result.arc = trace(:,3);
    end
end
result.input = trip;
assert(~isempty(result.t) && result.t(end)>=trip.t(end)-0.11 && ...
    all(isfinite([result.east;result.north;result.arc])), 'Неполный расчёт.');
fprintf('Интеграл скорости %.1f м, точек траектории %d.\n',result.path_m,numel(result.t));
if nargout==0
    figure('Name','Навигация','Color','w');
    hold on
    if ~isempty(result.arc)
        d = roads.data;
        x = [d(:,1),d(:,1)+d(:,3),nan(size(d,1),1)].';
        y = [d(:,2),d(:,2)+d(:,4),nan(size(d,1),1)].';
        plot(x(:),y(:),'Color',[0.8 0.8 0.8]);
        circle = linspace(0,2*pi,101);
        plot(10*cos(circle),10*sin(circle),'k--');
        plot(0,0,'kx');
        if result.poorFit
            title('Плохое согласование с движением — проверьте старт');
        elseif result.ambiguous
            title('Старт неоднозначен — показан один из вариантов');
        end
        xlabel('Восток, м'); ylabel('Север, м');
    else
        xlabel('X, м'); ylabel('Y, м');
    end
    plot(result.east,result.north,'b-','LineWidth',1.5);
    plot(result.east(1),result.north(1),'go',result.east(end),result.north(end),'rs');
    axis equal
    grid on
end
end

function out = simulateTrip(trip,roads)
% Run a disposable instance so an open diagram and its callbacks stay intact.
modelDir = fileparts(mfilename('fullpath'));
tmp = tempname;
mkdir(tmp);
[~,name] = fileparts(tmp);
name = matlab.lang.makeValidName(['trip_' name]);
file = fullfile(tmp,[name '.slx']);
cleanup = onCleanup(@() closeTrip(name,tmp));
copyfile(fullfile(modelDir,'navigation_10m.slx'),file);
load_system(file);
set_param(name,'InitFcn','','StopTime',num2str(trip.t(end),17));
vars = trip_variables(trip,roads);
in = Simulink.SimulationInput(name);
names = fieldnames(vars);
for k = 1:numel(names)
    in = in.setVariable(names{k},vars.(names{k}));
end
out = sim(in);
end

function closeTrip(name,tmp)
if bdIsLoaded(name), close_system(name,0); end
rmdir(tmp,'s');
end
