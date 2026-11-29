function [roads, net, fixes, matches, trip] = step6_run_bins(data_dir, diagnostics, osm_file, prepare_only)
% Подаёт реальные данные телефона в BINS1 из модели преподавателя.

% Входные порты (проверено чтением .mdl, номера портов - не угадано):
%   1 = a             (м/с^2, в осях машины)
%   2 = w             (рад/с, в осях машины)
%   3 = start r       (начальное положение, земные оси)
%   4 = start v       (начальная скорость, земные оси)
%   5 = start angles  (начальные углы [тета; псi; гамма])
% Выходные порты: 1 = r_e, 2 = v_e, 3 = ang

if nargin < 1 || isempty(data_dir)
    data_dir = fullfile('..', 'data', 'phone_B_phyphox');
end
if nargin < 2
    diagnostics = true;
end

if nargin < 3 || isempty(osm_file)
    osm_file = fullfile('..','osm_map','map.osm');
end
if nargin < 4
    prepare_only = false;
end
if prepare_only
    step6_prepare_real_data(data_dir, false);
    step6_initial_conditions();
end

if ~exist(fullfile('..','figs'), 'dir')
    mkdir(fullfile('..','figs'));
end

load('step6_initial_conditions.mat');   % t_run, a_run, w_run, theta0, psi0, gamma0, v0, r0, t_course_anchor
% Совместимость с MAT-файлами, созданными старой версией шага.
if ~exist('t_run_start', 'var')
    previous = load('step6_real_data.mat', 't_fixed');
    t_run_start = previous.t_fixed(end) - t_run(end);
end

%% GPS в общей системе ENU
locB = readtable(fullfile(data_dir, 'Location.csv'), 'VariableNamingRule','preserve');
t_gps = locB.("Time (s)");
lat_deg = locB.("Latitude (°)");
lon_deg = locB.("Longitude (°)");
h_gps   = locB.("Height (m)");
hacc_gps = locB.("Horizontal Accuracy (m)");
v_raw = locB.("Velocity (m/s)");
if iscell(v_raw), v_check = str2double(v_raw); else, v_check = v_raw; end

course = locB.("Direction (°)");
if ~isnumeric(course), course = str2double(course); end
good = hacc_gps >= 0 & hacc_gps < 20 & isfinite(v_check) & v_check >= 0 & ...
    isfinite(t_gps) & isfinite(lat_deg) & isfinite(lon_deg) & isfinite(h_gps);
indices = find(good);
[t_gps_good, order] = unique(t_gps(indices), 'sorted');
indices = indices(order);
if numel(indices) < 2
    error('Для привязки нужны хотя бы две достоверные GPS-точки.');
end
origin = [mean(lat_deg(indices)), mean(lon_deg(indices)), mean(h_gps(indices))];
lat0 = deg2rad(origin(1));
lon0 = deg2rad(origin(2));
addpath(fullfile(fileparts(mfilename('fullpath')), '..', 'osm_map'));
[gps_east, gps_north] = wgs84_to_enu(lat_deg(indices), lon_deg(indices), ...
    h_gps(indices), origin(1), origin(2), origin(3));
fixes = [t_gps_good, gps_east, gps_north, v_check(indices), course(indices), hacc_gps(indices)];

%% Входы сохранённой схемы BINS1_gps_roads.mdl
roads = read_osm_roads(osm_file, origin(1), origin(2), origin(3));
net = road_network(roads);
ids = find(t_gps_good >= t_run_start & t_gps_good <= t_run_start+t_run(end));
if isempty(ids), error('GPS и время прогона БИНС не пересекаются.'); end
ticks = ceil(round((t_gps_good(ids)-t_run_start)*100, 8));
for k = 2:numel(ticks)
    ticks(k) = max(ticks(k), ticks(k-1)+1);
end
% Переход внутри предыдущего интервала 10 мс исключает промах
% из-за округления на границе такта дискретного источника.
gps_events = [max(0, (ticks-0.5)/100), ids];
if ticks(1) > 0, gps_events = [0 0; gps_events]; end
% Входы модели в исходных осях телефона. Поворот выполняют два
% матричных блока Gain в схеме, с одинаковым базисом для a и w.
axes_data = load('step6_real_data.mat', 'C');
trip.phone_to_vehicle = axes_data.C.';
acc = readtable(fullfile(data_dir,'Accelerometer.csv'), 'VariableNamingRule','preserve');
gyro = readtable(fullfile(data_dir,'Gyroscope.csv'), 'VariableNamingRule','preserve');
acc_xyz = acc{:, {'X (m/s^2)','Y (m/s^2)','Z (m/s^2)'}};
gyro_xyz = gyro{:, {'X (rad/s)','Y (rad/s)','Z (rad/s)'}};
trip.accel = [t_run, interp1(acc.("Time (s)"), acc_xyz, t_run_start+t_run, 'linear','extrap')];
trip.gyro = [t_run, interp1(gyro.("Time (s)"), gyro_xyz, t_run_start+t_run, 'linear','extrap')];
trip.r0 = r0;
trip.v0 = v0;
trip.angles = [theta0, psi0, gamma0];
trip.stop_time = max(t_run(end), ticks(end)/100);
trip.events = gps_events;
trip.net = net;
trip.fixes = fixes;
matches = [];
if prepare_only
    return
end
mdl = 'BINS1_gps_roads';
simInput = Simulink.SimulationInput(mdl);
simInput = simInput.setVariable('trip', trip);
simInput = simInput.setModelParameter('ReturnWorkspaceOutputs', 'on');
simOut = sim(simInput);
log = simOut.get('road_matches');
matches = log(log(:,1)>0 & [true; diff(log(:,1))~=0], :);
if ~isequal(matches(:,1), ids)
    error('В журнале Simulink пропущены GPS-измерения.');
end
trajectory = simOut.get('bins_state');
t_out = trajectory.Time;
y_out = trajectory.Data;
r_e = y_out(:, 1:3);
v_e = y_out(:, 4:6);
ang = y_out(:, 7:9);

fprintf('БИНС прогнан: %d отсчётов, %.1f с\n', numel(t_out), t_out(end));

%% 4) Переводим r_e (земные оси БИНС: X=север, Z=восток - см. обсуждение в чате)
%     в те же (восток, север), и совмещаем с GPS в ОДНОЙ надёжной точке -
%     в момент t_course_anchor (где мы и брали курс), а не с нуля: там,
%     где обе траектории ещё должны совпадать по построению.
bins_north = r_e(:,1);
bins_east  = r_e(:,3);

t_anchor_run = t_course_anchor - t_run_start;   % тот же момент, но от начала прогона (t_run начинается с 0)

gps_east_at_anchor  = interp1(t_gps_good, gps_east,  t_course_anchor);
gps_north_at_anchor = interp1(t_gps_good, gps_north, t_course_anchor);
bins_east_at_anchor  = interp1(t_out, bins_east,  t_anchor_run);
bins_north_at_anchor = interp1(t_out, bins_north, t_anchor_run);

offset_east  = gps_east_at_anchor  - bins_east_at_anchor;
offset_north = gps_north_at_anchor - bins_north_at_anchor;

bins_east_aligned  = bins_east  + offset_east;
bins_north_aligned = bins_north + offset_north;

%% 5) Ошибка во времени (расстояние БИНС-GPS, только там, где GPS "хороший")
bins_east_at_gps  = interp1(t_out, bins_east_aligned,  t_gps_good - t_run_start, 'linear', NaN);
bins_north_at_gps = interp1(t_out, bins_north_aligned, t_gps_good - t_run_start, 'linear', NaN);
err_dist = hypot(bins_east_at_gps - gps_east, bins_north_at_gps - gps_north);

for thresh = [10 100 1000]
    i_cross = find(err_dist > thresh, 1, 'first');
    if isempty(i_cross)
        fprintf('Ошибка не достигла %d м за всю запись\n', thresh);
    else
        fprintf('Ошибка достигает %d м примерно на t = %.1f с\n', thresh, t_gps_good(i_cross));
    end
end

%% 6) Графики
if diagnostics
    figure('Name', 'БИНС на реальных данных vs GPS');

    subplot(1,2,1);
    plot(gps_east, gps_north, 'k.-', 'DisplayName', 'GPS'); hold on;
    plot(bins_east_aligned, bins_north_aligned, 'r-', 'DisplayName', 'БИНС (реальные данные)');
    plot(gps_east_at_anchor, gps_north_at_anchor, 'bo', 'MarkerFaceColor','b', 'DisplayName', 'точка привязки курса');
    grid on; axis equal; xlabel('восток, м'); ylabel('север, м');
    legend('Location','best');
    title('Траектория: БИНС vs GPS');

    subplot(1,2,2);
    plot(t_gps_good, err_dist, 'm');
    grid on; xlabel('время, с'); ylabel('ошибка, м');
    title('Расхождение БИНС-GPS во времени');

    saveas(gcf, fullfile('..','figs','step6_bins_vs_gps.png'));
end

%% 7) Сохраняем для следующего шага (наложение на карту OSM)
save('step6_run_bins_result.mat', 'gps_east', 'gps_north', ...
    'bins_east_aligned', 'bins_north_aligned', 'gps_east_at_anchor', 'gps_north_at_anchor', ...
    'lat0', 'lon0', 't_gps_good', 'err_dist');
end
