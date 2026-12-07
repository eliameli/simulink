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

ok = isfinite(tl) & tl>=0 & tl<=tEnd & isfinite(lat) & isfinite(lon) ...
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
plot(tv(down),v(down),'v','Color',red,'DisplayName','Торможение ≥ 0.5 м/с²');
timeAxes('Скорость, м/с'); xlim([0 tEnd]); legend('Location','best');
title('Скалярная скорость и участки изменения скорости');

%% 4. Ориентация смартфона из записи phyphox
to = O.("Time (s)")-t0raw;
io = to>=0 & to<=tEnd;
F(4) = newFig('Ориентация смартфона');
tiledlayout(3,1,'TileSpacing','compact');
names = {'Roll (°)','Pitch (°)','Yaw (°)'};
labels = {'Крен, °','Тангаж, °','Рыскание, °'};
for j = 1:3
    nexttile
    y = O.(names{j});
    plot(to(io),y(io),'Color',blue);
    grid on; ylabel(labels{j}); xlim([0 tEnd]);
    if j==1, title('Углы ориентации телефона по данным phyphox'); end
    if j==3, xlabel('Время от старта, с'); end
end

%% 5. Измеренный кватернион ориентации
q = O{io,{'w','x','y','z'}};
F(5) = newFig('Кватернион смартфона');
plot(to(io),q);
timeAxes('Компонента кватерниона');
legend('q_0 = w','q_1 = x','q_2 = y','q_3 = z','Location','best');
title('Кватернион ориентации из записи телефона');

%% 6. Сравнение способов определения курса
% БИНС: в схеме course = -psi.
% Гироскопическая оценка: плоское движение, вертикальная ось автомобиля Y.
% Магнитный курс: горизонтальные компоненты в установочных осях автомобиля.
% Без индивидуальной магнитной калибровки и поправки на склонение.
courseB = mod(-rad2deg(ang(:,2)),360);
wCar = w*C;
bias = reshape(b_w,1,3);
wy = wCar(:,2)-bias(2);
% Добавляем точный момент старта, чтобы интеграл начинался при t=0.
tGy = [0; tw(tw>0 & tw<=tEnd)];
wyGy = interp1(tw,wy,tGy,'linear');
courseGy = mod(courseB(1)-rad2deg(cumtrapz(tGy,wyGy)),360);

tm = M.("Time (s)")-t0raw;
mCar = M{:,{'X (µT)','Y (µT)','Z (µT)'}}*C;
im = tm>=0 & tm<=tEnd & hypot(mCar(:,1),mCar(:,3))>0;
courseMag = mod(atan2d(-mCar(im,3),mCar(im,1)),360);

ig = idx(isfinite(dirGPS(idx)) & dirGPS(idx)>=0 & dirGPS(idx)<=360 ...
       & isfinite(vel(idx)) & vel(idx)>=5);
F(6) = newFig('Сравнение курса');
% Точки исключают ложные вертикальные линии при переходе 359° → 0°.
plot(tm(im),courseMag,'.','MarkerSize',2,'Color',[.72 .72 .72], ...
    'DisplayName','Магнитный, без калибровки'); hold on
plot(tGy,courseGy,'.','MarkerSize',3,'Color',red, ...
    'DisplayName','Интеграл вертикального гироскопа');
plot(th,courseB,'.','MarkerSize',3,'Color',blue,'DisplayName','БИНС');
plot(tl(ig),mod(dirGPS(ig),360),'ko','MarkerSize',3, ...
    'DisplayName','GPS при скорости ≥ 5 м/с');
timeAxes('Курс, °'); ylim([0 360]); yticks(0:45:360);
legend('Location','best'); title('Курс автомобиля по четырём источникам');

%% 7. Теоретический рост ошибки
tTheory = (0:0.5:100).';
ba = 0.01; bg = 1e-4; g = 9.81;
F(7) = newFig('Теоретический рост ошибки');
plot(tTheory,ba*tTheory.^2/2,'LineWidth',1.6); hold on
plot(tTheory,g*bg*tTheory.^3/6,'LineWidth',1.6);
grid on; xlabel('Время автономной работы, с'); ylabel('Ошибка положения, м');
legend('Смещение акселерометра 0.01 м/с²', ...
       'Смещение гироскопа наклона 0.0001 рад/с','Location','northwest');
title('Расчёт при постоянном смещении датчика');

%% 8. Экспериментальное расхождение автономной БИНС и GPS
dE = interp1(tr,binsE,tg)-gE;
dN = interp1(tr,binsN,tg)-gN;
F(8) = newFig('Координатная ошибка БИНС относительно GPS');
plot(tg,dE,'.','DisplayName','Восток, БИНС − GPS'); hold on
plot(tg,dN,'.','DisplayName','Север, БИНС − GPS');
plot(tg,hypot(dE,dN),'k.','DisplayName','Горизонтальный модуль');
timeAxes('Расхождение, м'); legend('Location','best');
title('Автономная БИНС в моменты GPS-измерений');

%% Геометрия дорожной сети
% Объединяем прямое и обратное направления для геометрических рисунков.
[~,keep] = unique(sort(roads(:,7:8),2),'rows','stable');
seg = roads(keep,:);
x0 = seg(:,1); y0 = seg(:,2);
dx = seg(:,3); dy = seg(:,4);
mapX = reshape([x0, x0+dx, nan(size(x0))].',[],1);
mapY = reshape([y0, y0+dy, nan(size(y0))].',[],1);
nodes = unique([x0,y0; x0+dx,y0+dy],'rows');

%% 9. Граф OSM
F(9) = newFig('Дорожная сеть OSM');
plot(mapX,mapY,'-','Color',grey,'DisplayName','Дорожные сегменты'); hold on
plot(nodes(:,1),nodes(:,2),'.','MarkerSize',4,'Color',blue, ...
    'DisplayName','Вершины');
mapAxes(); legend('Location','best');
title(sprintf('Дорожная сеть OSM — %d вершин, %d геометрических сегментов', ...
    size(nodes,1),size(seg,1)));

%% 10. Ближайший сегмент и проекция
% Учебная точка задана вручную относительно начала координат.
P = origin + [18 26];
[dist,j,proj] = nearestRoad(P(1),P(2),seg);
F(10) = newFig('Проекция точки на сегмент');
plot(mapX,mapY,'-','Color',grey,'HandleVisibility','off'); hold on
plot(x0(j)+[0 dx(j)],y0(j)+[0 dy(j)],'b-','LineWidth',3, ...
    'DisplayName','Ближайший сегмент');
plot([P(1) proj(1)],[P(2) proj(2)],'k--','DisplayName','Расстояние');
plot(P(1),P(2),'ro','MarkerFaceColor','r','DisplayName','Заданная точка');
plot(proj(1),proj(2),'bo','MarkerFaceColor','b','DisplayName','Проекция');
text(proj(1),proj(2),sprintf('  Q (%.1f, %.1f) м',proj(1),proj(2)), ...
    'VerticalAlignment','top');
mapAxes();
xlim([min([P(1),proj(1)])-45 max([P(1),proj(1)])+45]);
ylim([min([P(2),proj(2)])-45 max([P(2),proj(2)])+45]);
legend('Location','best'); title(sprintf('Расстояние до дороги %.2f м',dist));

%% 11. Расстояние от автономной БИНС до ближайшей дороги
% Для отчёта достаточно 1 отсчёта в секунду. Проверяем все сегменты.
td = unique([(0:1:tEnd).'; tEnd]);
xe = interp1(tr,binsE,td);
yn = interp1(tr,binsN,td);
roadDist = zeros(size(td));
for j = 1:numel(td)
    roadDist(j) = nearestRoad(xe(j),yn(j),seg);
end
F(11) = newFig('Расстояние от БИНС до сети OSM');
plot(td,roadDist,'Color',red,'LineWidth',1.3);
timeAxes('Минимальное расстояние, м');
title('Расстояние от инерциальной траектории до ближайшего сегмента OSM');

%% 12. Итоговое сравнение — общий вид и увеличение маршрута
F(12) = newFig('Сравнение траекторий');
tiledlayout(1,2,'TileSpacing','compact');
for panel = 1:2
    nexttile
    plot(mapX,mapY,'-','Color',grey,'HandleVisibility','off'); hold on
    plot(binsE,binsN,'-','Color',red,'LineWidth',1.3, ...
        'DisplayName','Автономная БИНС');
    roadN = interp1(tn,rn,te);
    plot(re,roadN,'-','Color',blue,'LineWidth',1.6, ...
        'DisplayName','RoadTracker с резервом');
    plot(gE,gN,'k.','MarkerSize',5,'DisplayName','GPS для сравнения');
    plot(origin(1),origin(2),'go','MarkerFaceColor','g','DisplayName','Старт');
    mapAxes();
    if panel==1
        fitWindow([binsE;re;gE],[binsN;roadN;gN]);
        title('Полная инерциальная траектория');
    else
        fitWindow([re;gE],[roadN;gN]);
        title('Участок дорожного маршрута');
        legend('Location','best');
    end
end

%% Экспорт и контрольные числа
files = {'01_accelerometer','02_gyroscope','03_speed','04_attitude', ...
    '05_quaternion','06_heading','07_theory','08_ins_error', ...
    '09_osm_graph','10_projection','11_distance_to_road','12_trajectories'};
for j = 1:numel(F)
    exportgraphics(F(j),fullfile(outDir,[files{j} '.png']),'Resolution',300);
    savefig(F(j),fullfile(outDir,[files{j} '.fig']));
end

eRoad = interp1(te,re,tg)-gE;
nRoad = interp1(tn,rn,tg)-gN;
insError = hypot(dE,dN);
roadError = hypot(eRoad,nRoad);
disp(table(["Автономная БИНС";"RoadTracker с резервом"], ...
    [insError(end);roadError(end)], [median(insError);median(roadError)], ...
    [max(insError);max(roadError)], ...
    'VariableNames',{'Method','Final_m','Median_m','Max_m'}))
fprintf('Сохранено 12 рисунков PNG и 12 файлов FIG в %s\n',outDir);
end

%% Вспомогательные функции
function x = numericColumn(x)
    if ~isnumeric(x), x = str2double(string(x)); end
    x = double(x(:));
end

function [t,x] = signal(out,name,n)
    s = out.get(name);
    assert(isa(s,'timeseries'), ...
        'Для %s нужен формат To Workspace = Timeseries.',name);
    t = s.Time(:);
    x = squeeze(double(s.Data));
    if n==1
        x = x(:);
    elseif size(x,1)~=numel(t) && size(x,2)==numel(t)
        x = x.';
    end
    assert(size(x,1)==numel(t) && size(x,2)==n, ...
        'Неожиданная размерность журнала %s.',name);
    [t,j] = unique(t,'last');
    x = x(j,:);
end

function f = newFig(name)
    f = figure('Name',name,'Color','w','NumberTitle','off', ...
               'Position',[80 80 1050 570]);
end

function timeAxes(y)
    grid on; xlabel('Время от ручного старта, с'); ylabel(y);
end

function mapAxes()
    axis equal; grid on; xlabel('Восток, м'); ylabel('Север, м');
end

function fitWindow(x,y)
    x = x(isfinite(x)); y = y(isfinite(y));
    pad = max(15,0.04*max([max(x)-min(x),max(y)-min(y)]));
    xlim([min(x)-pad,max(x)+pad]); ylim([min(y)-pad,max(y)+pad]);
end

function [dist,j,Q] = nearestRoad(e,n,seg)
    % Проекция на конечный отрезок. Ограничение [0,1] учитывает его концы.
    dx = seg(:,3); dy = seg(:,4);
    f = ((e-seg(:,1)).*dx + (n-seg(:,2)).*dy)./(dx.^2+dy.^2);
    f = max(0,min(1,f));
    px = seg(:,1)+f.*dx;
    py = seg(:,2)+f.*dy;
    [dist,j] = min(hypot(px-e,py-n));
    Q = [px(j),py(j)];
end