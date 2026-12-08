% Настройки тестовой записи bus_247. Время указано по исходному CSV.
binsDir = fileparts(fileparts(mfilename('fullpath')));
mapDir = fullfile(binsDir,'osm_map');
dataDir = fullfile(binsDir,'data','bus_247');
addpath(mapDir,fileparts(mfilename('fullpath')));

startConfig = readtable(fullfile(dataDir,'Start.txt'),'Delimiter',',');
assert(height(startConfig)==1 && all(isfinite(startConfig{1,:})), ...
    'В Start.txt ожидается одна строка начальных условий.');
t0raw = startConfig.StartCSV_s;
lat0 = startConfig.Latitude_deg;
lon0 = startConfig.Longitude_deg;
startArc = startConfig.StartArc;
startHeading = startConfig.Heading_deg;
phoneForward = [0 1 0];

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
assert(abs(mod(r(6)-startHeading+180,360)-180)<0.02, ...
    'Проверь версию карты и нумерацию стартовой дуги bus_247.');
fraction = max(0,min(1,-dot(r(1:2),r(3:4))/r(5)^2));
roadStart = [startArc, fraction*r(5)];
eastStart  = r(1) + fraction*r(3);
northStart = r(2) + fraction*r(4);
psi0 = -deg2rad(startHeading);               % в модели course = -psi

%% Скалярная скорость для groundVelocity и RoadTracker
speedInput = readtable(fullfile(dataDir,'Speed.csv'));
assert(height(speedInput)==numel(t) && all(abs(speedInput.ModelTime_s-t)<1e-8), ...
    'Speed.csv должен покрывать всю шкалу модели с шагом 0.01 с.');
speed = speedInput.Speed_mps;
assert(all(isfinite(speed) & speed>=0),'Недопустимое значение скорости.');
gps_speed = setinterpmethod(timeseries(speed,t),'zoh');

% Боковой канал отображения отключён. Эталон читается после sim.
gps_filter_in = setinterpmethod(timeseries(zeros(2,3),[0;t(end)]),'zoh');

% Совместимость с копией, где остались боковые блоки старой привязки.
gpsFixIndex = timeseries([0;0],[0;t(end)]);
fixes = zeros(1,6);

fprintf('Старт %.1f с CSV | дуга %d | смещение %.3f м | курс %.2f°\n', ...
        t0raw,startArc,roadStart(2),mod(startHeading,360));
