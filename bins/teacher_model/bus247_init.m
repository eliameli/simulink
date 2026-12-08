% Настройки тестовой записи bus_247. Время указано по исходному CSV.
binsDir = fileparts(fileparts(mfilename('fullpath')));
mapDir = fullfile(binsDir,'osm_map');
dataDir = fullfile(binsDir,'data','bus_247');
addpath(mapDir,fileparts(mfilename('fullpath')));

t0raw = 75.01;
lat0 = 55.72630034050915;
lon0 = 37.828489042162914;
startArc = 994;
phoneForward = [0 1 0];

if ~exist('showGPSReference','var')
    showGPSReference = true;
end

%% ИМУ и начальные условия
A = readtable(fullfile(dataDir,'Accelerometer.csv'),'VariableNamingRule','preserve');
W = readtable(fullfile(dataDir,'Gyroscope.csv'),'VariableNamingRule','preserve');

ta = A.("Time (s)");
tw = W.("Time (s)");
a = A{:,{'X (m/s^2)','Y (m/s^2)','Z (m/s^2)'}};
w = W{:,{'X (rad/s)','Y (rad/s)','Z (rad/s)'}};
assert(all(diff(ta)>0) && all(diff(tw)>0),'Проверь время ИМУ.');

% Пять секунд покоя непосредственно перед ручным стартом.
qa = ta >= t0raw-5 & ta <= t0raw;
qw = tw >= t0raw-5 & tw <= t0raw;
assert(nnz(qa)>1 && nnz(qw)>1 && ...
       max(ta(qa))-min(ta(qa))>4.9 && max(tw(qw))-min(tw(qw))>4.9 && ...
       max(vecnorm(w(qw,:),2,2))<0.03,'Проверь окно покоя перед стартом.');

up = mean(a(qa,:),1);
up = up/norm(up);
fwd = phoneForward - dot(phoneForward,up)*up;
assert(norm(fwd)>1e-3,'Проверь направление крепления телефона.');
fwd = fwd/norm(fwd);
C = [fwd(:), up(:), cross(fwd,up).'];

t = (0:0.01:(min(ta(end),tw(end))-t0raw)).';
assert(numel(t)>=2,'Старт за пределами записи.');
acc_in  = timeseries(interp1(ta,a,t0raw+t)*C,t);
gyro_in = timeseries(interp1(tw,w,t0raw+t)*C,t);
b_w = mean(w(qw,:),1)*C;

r0 = [0 0 0];
v0 = [0 0 0];
theta0 = 0;
gamma0 = 0;
roadStartTime = 0;
manualStopTime = t(end);

%% Карта, ручная точка и начальный курс
net = road_network(read_osm_roads(fullfile(mapDir,'add','map_bus_247.osm'),lat0,lon0,0));
roadData = [net.x(net.s), net.y(net.s), net.dx, net.dy, ...
            net.len, net.heading, net.s, net.t, ...
            net.first(net.t), net.first(net.t+1)-1];

% В этой системе координат введённая стартовая точка имеет EN = [0 0].
% Проецируем только эту точку на вручную выбранное направленное ребро.
r = roadData(startArc,:);
assert(abs(mod(r(6)-194.3771+180,360)-180)<0.02, ...
    'Проверь версию карты и нумерацию стартовой дуги bus_247.');
fraction = max(0,min(1,-dot(r(1:2),r(3:4))/r(5)^2));
roadStart = [startArc, fraction*r(5)];
eastStart  = r(1) + fraction*r(3);
northStart = r(2) + fraction*r(4);
psi0 = -deg2rad(r(6));               % в модели course = -psi

%% Скалярная скорость для groundVelocity и RoadTracker
L = readtable(fullfile(dataDir,'Location.csv'),'VariableNamingRule','preserve');
tl = L.("Time (s)");
v = L.("Velocity (m/s)");
if ~isnumeric(v), v = str2double(string(v)); end

ok = isfinite(tl) & isfinite(v) & v>=0;
[ts,k] = unique(tl(ok),'last');
vs = v(ok);
vs = vs(k);
assert(numel(ts)>=2 && any(ts>=t0raw & ts<=t0raw+t(end)), ...
       'Нет пригодной скорости для прогона.');

% Между измерениями удерживаем последнюю поступившую скорость.
speed = zeros(size(t));
q = t0raw+t >= ts(1);
speed(q) = interp1(ts,vs,min(t0raw+t(q),ts(end)),'previous');
gps_speed = setinterpmethod(timeseries(speed,t),'zoh');

%% Координаты только для отдельного графика GPS_Filter
td = 0;
plotData = [0 0 0];
if showGPSReference
    lat = L.("Latitude (°)");
    lon = L.("Longitude (°)");
    ok = isfinite(tl) & isfinite(lat) & isfinite(lon) ...
       & tl>t0raw & tl<=t0raw+t(end);
    [tg,k] = unique(tl(ok)-t0raw,'last');
    lat = lat(ok);
    lon = lon(ok);
    [E,N] = wgs84_to_enu(lat(k),lon(k),0,lat0,lon0,0);
    td = [td; tg];
    plotData = [plotData; tg,E,N];
end
if td(end)<t(end)
    td(end+1,1) = t(end);
    plotData(end+1,:) = plotData(end,:);
end
gps_filter_in = setinterpmethod(timeseries(plotData,td),'zoh');

% Совместимость с копией, где остались боковые блоки старой привязки.
gpsFixIndex = timeseries([0;0],[0;t(end)]);
fixes = zeros(1,6);

fprintf('Старт %.1f с CSV | дуга %d | смещение %.3f м | курс %.2f°\n', ...
        t0raw,startArc,roadStart(2),mod(r(6),360));