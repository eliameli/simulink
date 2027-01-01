function a = analyze_trip(r,archive,draw)
% ANALYZE_TRIP Compare a completed run_trip result with a raw phyphox ZIP.
% The sensor clock must match the archive. No navigation state is updated.
if nargin<3, draw = true; end
assert(~isempty(r.arc),'Для проверки нужен результат с картой.');
if nargin<2 || isempty(archive)
    [file,folder] = uigetfile('*.zip','Исходный архив phyphox этой поездки');
    if isequal(file,0), a = []; return; end
    archive = fullfile(folder,file);
end
tmp = tempname;
mkdir(tmp);
cleanup = onCleanup(@() rmdir(tmp,'s'));
unzip(archive,tmp);
read = @(name) readChannel(fullfile(tmp,'data',['loc' name '.bin']));
t = read('_time')-r.input.start;
lat = read('Lat'); lon = read('Lon');
v = read('V'); heading = read('Dir');
assert(isequal(size(t),size(lat),size(lon),size(v),size(heading)), ...
    'В архиве различаются размеры каналов GPS.');
pose = r.input.pose;
[x,y] = wgs84_to_enu(lat,lon,0,pose(1),pose(2),0);
ok = t>=r.t(1) & t<=r.t(end) & isfinite(x) & isfinite(y);
assert(nnz(ok)>=2,'Нет достаточного перекрытия GPS и расчёта.');
t = t(ok); x = x(ok); y = y(ok);
assert(all(diff(t)>0),'Нарушена последовательность времени GPS.');
e = interp1(r.t,r.east,t,'linear');
n = interp1(r.t,r.north,t,'linear');
dist = hypot(e-x,n-y);
assert(all(isfinite(dist)),'Проверьте координаты RoadTracker.');
course = interp1(r.input.t,unwrap(r.input.course),t)*180/pi;
delta = abs(mod(course-heading(ok)+180,360)-180);
moving = v(ok)>5 & isfinite(v(ok)) & isfinite(delta) & heading(ok)>=0 & heading(ok)<=360;
delta(~moving) = NaN;
a.Count = numel(t);
a.Final_m = dist(end);
a.Median_m = median(dist);
a.RMSE_m = sqrt(mean(dist.^2));
[a.Max_m,k] = max(dist);
a.Peak_s = t(k);
a.CourseCount = nnz(moving);
a.MedianCourse_deg = NaN;
if any(moving), a.MedianCourse_deg = median(delta(moving)); end
a.Track_m = sum(hypot(diff(r.east),diff(r.north)));
a.Time_s = t;
a.Error_m = dist;
a.CourseError_deg = delta;
fprintf('Путь по скорости %.1f м, длина линии %.1f м\n',r.path_m,a.Track_m);
fprintf('GPS-точек %d | медиана %.2f м | RMSE %.2f м | финиш %.2f м\n', ...
    a.Count,a.Median_m,a.RMSE_m,a.Final_m);
fprintf('Пик %.2f м на %.2f с модели | медиана по курсу %.2f град. (%d точек)\n', ...
    a.Max_m,a.Peak_s,a.MedianCourse_deg,a.CourseCount);
if ~draw, return; end

R = read_osm_roads(r.map,pose(1),pose(2),0);
blue = [0.02 0.32 0.73]; orange = [0.88 0.30 0.07];
figure('Color','w','Name','Проверка маршрута');
xx = [R.x(R.s),R.x(R.t),nan(numel(R.s),1)].';
yy = [R.y(R.s),R.y(R.t),nan(numel(R.s),1)].';
plot(xx(:),yy(:),'Color',[0.82 0.84 0.86]); hold on
plot(r.east,r.north,'Color',blue,'LineWidth',1.8);
plot(x,y,'.','Color',orange,'MarkerSize',7);
plot(r.east(1),r.north(1),'g^','MarkerFaceColor','g');
plot(r.east(end),r.north(end),'rs','MarkerFaceColor','r');
axis equal; grid on
xx = [x;r.east(:)]; yy = [y;r.north(:)];
xlim([min(xx)-80 max(xx)+80]); ylim([min(yy)-80 max(yy)+80]);
xlabel('Восток, м'); ylabel('Север, м'); title('Траектория на карте OpenStreetMap');
legend('Дороги © OpenStreetMap contributors','RoadTracker','GPS','Старт','Финиш','Location','southoutside');

figure('Color','w','Name','Проверка движения');
subplot(3,1,1); plot(r.input.t,r.input.speed,'Color',blue); grid on
ylabel('Скорость, м/с'); title('Скорость на входе трекера'); xlim([0 r.t(end)]);
subplot(3,1,2); plot(t,dist,'Color',blue); hold on
plot([0 r.t(end)],a.RMSE_m*[1 1],'k--'); plot(t(k),dist(k),'ro','MarkerFaceColor','r');
grid on; ylabel('Расхождение, м'); xlim([0 r.t(end)]);
title(sprintf('Положение относительно GPS, RMSE %.2f м',a.RMSE_m));
subplot(3,1,3); plot(t,delta,'.','Color',orange); grid on
title('Абсолютная разность курса и направления GPS при скорости выше 5 м/с');
ylabel('Угол, градусы'); xlabel('Время от старта модели, с'); xlim([0 r.t(end)]);
end

function v = readChannel(path)
fid = fopen(path,'rb','ieee-le');
assert(fid>=0,'Нет канала %s. Выберите ZIP с двоичными данными phyphox.',path);
cleanup = onCleanup(@() fclose(fid));
v = fread(fid,Inf,'double');
end
