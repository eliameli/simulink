function make_road_figures(out,dataDir,t0raw,roads,start,C,b_w,gps_speed)
% 12 рисунков по записи телефона B и завершённому прогону RoadTracker.
% t0raw — время ручного старта по часам CSV, для текущего опыта 290.4 с.
% C — матрица перехода из осей телефона в оси автомобиля из road_manual_init.

outDir = fullfile(fileparts(mfilename('fullpath')),'figs','report_phone_B');
if ~isfolder(outDir), mkdir(outDir); end

readCSV = @(name) readtable(fullfile(dataDir,name), ...
                            'VariableNamingRule','preserve');
A = readCSV('Accelerometer.csv');
W = readCSV('Gyroscope.csv');
M = readCSV('Magnetometer.csv');
O = readCSV('Orientation.csv');
L = readCSV('Location.csv');

% Журналы одного и того же прогона
[tr,r]   = signal(out,'r_try',3);
[th,ang] = signal(out,'ang_try',3);
[te,re]  = signal(out,'roadEastLog',1);
[tn,rn]  = signal(out,'roadNorthLog',1);

% Одна общая стартовая точка на карте.
% БИНС выдаёт перемещение от старта в земных осях.
arc0 = start(1);
f0 = start(2)/roads(arc0,5);
origin = roads(arc0,1:2) + f0*roads(arc0,3:4);
binsE = origin(1) + r(:,3)-r(1,3);
binsN = origin(2) + r(:,1)-r(1,1);
tEnd = min([tr(end),th(end),te(end),tn(end)]);

% Используем ENU-начало текущего опыта, заданное в road_manual_init.
% Эти lat0/lon0 используются только для перевода контрольного GPS в метры.
lat0 = evalin('base','lat0');
lon0 = evalin('base','lon0');

tl = L.("Time (s)")-t0raw;
lat = L.("Latitude (°)");
lon = L.("Longitude (°)");
acc = numericColumn(L.("Horizontal Accuracy (m)"));
vel = numericColumn(L.("Velocity (m/s)"));
dirGPS = numericColumn(L.("Direction (°)"));

tBegin = max([0,tr(1),th(1),te(1),tn(1)]);
ok = isfinite(tl) & tl>=tBegin & tl<=tEnd & isfinite(lat) & isfinite(lon) ...
    & isfinite(acc) & acc>=0 & acc<20;
idx = find(ok);
[tg,k] = unique(tl(idx),'last');
idx = idx(k);
assert(~isempty(idx),'Нет пригодных GPS-точек для контрольных графиков.');
[gE,gN] = wgs84_to_enu(lat(idx),lon(idx),0,lat0,lon0,0);

% Цвета сохраняют значение на всех рисунках с траекториями.
blue = [0.00 0.32 0.69];
red  = [0.78 0.23 0.12];
grey = [0.75 0.77 0.79];
F = gobjects(12,1);

%% 1. Акселерометр — исходные оси телефона
ta = A.("Time (s)")-t0raw;
a = A{:,{'X (m/s^2)','Y (m/s^2)','Z (m/s^2)'}};
use = ta>=0 & ta<=tEnd;
F(1) = newFig('Акселерометр телефона B');
plot(ta(use),a(use,:));
timeAxes('Удельная сила, м/с²');
legend('a_x','a_y','a_z','Location','best');
title('Удельная сила в осях телефона');

%% 2. Гироскоп — исходные оси телефона
tw = W.("Time (s)")-t0raw;
w = W{:,{'X (rad/s)','Y (rad/s)','Z (rad/s)'}};
useW = tw>=0 & tw<=tEnd;
F(2) = newFig('Гироскоп телефона B');
plot(tw(useW),w(useW,:));
timeAxes('Угловая скорость, рад/с');
legend('\omega_x','\omega_y','\omega_z','Location','best');
title('Угловая скорость в осях телефона');

%% 3. Скорость и режим движения
% Линия — фактический вход модели. Маркеры — измерения из CSV.
% Пороговые обозначения нужны только для рисунка.
isV = isfinite(tl) & isfinite(vel) & vel>=0 & tl>=0 & tl<=tEnd;
[tv,k] = unique(tl(isV),'last');
v = vel(isV); v = v(k);
dt = diff(tv);
dvdt = [NaN; diff(v)./dt];
dvdt([false; dt>2.5]) = NaN;           % не классифицируем разрывы
stop = v<=0.5;
up   = ~stop & dvdt>=0.5;
down = ~stop & dvdt<=-0.5;

F(3) = newFig('Скорость движения');
stairs(gps_speed.Time(:),double(gps_speed.Data(:)), ...
    'Color',blue,'DisplayName','Скорость на входе модели'); hold on
plot(tv(stop),v(stop),'ko','MarkerSize',4,'DisplayName','Скорость ≤ 0.5 м/с');
plot(tv(up),v(up),'^','Color',[0.1 0.55 0.25],'DisplayName','Разгон ≥ 0.5 м/с²');