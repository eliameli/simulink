function [roads, net, fixes, matches] = step6_run_bins(data_dir, diagnostics, osm_file)
% Подаёт реальные данные телефона в BINS1 из модели преподавателя.

% Входные порты (проверено чтением .mdl, номера портов - не угадано):
%   1 = a             (м/с^2, в осях машины)
%   2 = w             (рад/с, в осях машины)
%   3 = start r       (начальное положение, земные оси)
%   4 = start v       (начальная скорость, земные оси)
%   5 = start angles  (начальные углы [тета; псi; гамма])
% Выходные порты: 1 = r_e, 2 = v_e, 3 = ang

if nargin < 1
    data_dir = fullfile('..', 'data', 'phone_B_phyphox');
end
if nargin < 2
    diagnostics = true;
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

%% 1) Собираем единый входной сигнал для корневых портов (в порядке 1..5)
n = numel(t_run);
start_r_rep      = repmat(r0,            n, 1);
start_v_rep      = repmat(v0,            n, 1);
start_angles_rep = repmat([theta0, psi0, gamma0], n, 1);

u = [t_run, a_run, w_run, start_r_rep, start_v_rep, start_angles_rep];
% столбцы: t | a(3) | w(3) | start_r(3) | start_v(3) | start_angles(3)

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

%% 2) Настраиваем и запускаем модель
% ВАЖНО: берём BINS1, а не BINS. У "BINS" (как мы разобрали раньше по
% его схеме) нет внутри компенсации гравитации - в самой bins_model2.mdl
% он намеренно питается БЕЗгравитационным ускорением прямо от генератора
% траектории. Реальный акселерометр телефона всегда меряет С гравитацией
% (в покое ~9.8 м/с^2, не 0) - это ровно то, для чего сделан "BINS1" (там
% есть сумматор, вычитающий g). Отдельного файла BINS1.mdl в архиве нет -
% вырезаем эту подсистему из bins_model2.mdl один раз и сохраняем рядом.
with_map = nargin >= 3 && ~isempty(osm_file);
mdl = 'BINS1_standalone';
if with_map
    mdl = 'BINS1_gps_roads';
    roads = read_osm_roads(osm_file, origin(1), origin(2), origin(3));
    net = road_network(roads);
end
if ~isfile([mdl '.mdl']) && ~isfile([mdl '.slx'])
    load_system('bins_model2');
    new_system(mdl);
    add_block('bins_model2/BINS1', [mdl '/BINS1']);
    save_system(mdl);
    close_system('bins_model2', 0);
    fprintf('Создана модель %s с подсистемой BINS1\n', mdl);
end
load_system(mdl);
if with_map
    set_param([mdl '/BINS1'], 'Position', [225 90 360 305]);
end

% Внутри mdl - один блок, подсистема "BINS1" (5 входов, 3 выхода), без
% проводов наружу. Чтобы ExternalInput было куда подключать, добавляем
% корневые Inport/Outport и соединяем их с портами подсистемы. Каждый
% раз пересобираем заново (удаляя старые, если остались от предыдущего
% запуска) - так скрипт остаётся идемпотентным.
% сначала убираем все провода на верхнем уровне (чтобы не остались
% "висячие" соединения на портах подсистемы после удаления старых
% Inport/Outport-блоков - именно это вызывало ошибку "destination
% port already has a line connection" при повторном запуске)
root_lines = find_system(mdl, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line');
for k = 1:numel(root_lines)
    try, delete_line(root_lines(k)); catch, end
end

old_ports = [find_system(mdl, 'SearchDepth', 1, 'BlockType', 'Inport'); ...
             find_system(mdl, 'SearchDepth', 1, 'BlockType', 'Outport')];
for k = 1:numel(old_ports)
    delete_block(old_ports{k});
end

in_names = {'In_a', 'In_w', 'In_startr', 'In_startv', 'In_startangles'};
for k = 1:numel(in_names)
    add_block('simulink/Sources/In1', [mdl '/' in_names{k}], ...
        'Position', [40, 40 + 80*(k-1), 70, 60 + 80*(k-1)], ...
        'PortDimensions', '3');   % каждый вход - вектор из 3 чисел, не скаляр
    add_line(mdl, [in_names{k} '/1'], ['BINS1/' num2str(k)], 'autorouting', 'on');
end
out_names = {'Out_re', 'Out_ve', 'Out_ang'};
for k = 1:numel(out_names)
    add_block('simulink/Sinks/Out1', [mdl '/' out_names{k}], ...
        'Position', [460, 60 + 90*(k-1), 490, 80 + 90*(k-1)]);
    add_line(mdl, ['BINS1/' num2str(k)], [out_names{k} '/1'], 'autorouting', 'on');
end
if with_map
    % Дискретный источник выдаёт номер фикса, координаты и время берутся
    % из fixes. Индекс меняется только при поступлении нового измерения.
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
    for name = {'GPS', 'Привязка к дороге', 'Matched GPS'}
        path = [mdl '/' name{1}];
        if getSimulinkBlockHandle(path) ~= -1, delete_block(path); end
    end
    add_block('simulink/Sources/From Workspace', [mdl '/GPS'], ...
        'VariableName','gps_events', 'Interpolate','off', 'SampleTime','0.01', ...
        'OutputAfterFinalValue','Holding final value', 'Position',[30 420 130 460]);
    add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
        [mdl '/Привязка к дороге'], 'FunctionName','gps_road_block', ...
        'Parameters','road_geometry, gps_fixes', 'Position',[200 410 385 470]);
    add_block('simulink/Sinks/To Workspace', [mdl '/Matched GPS'], ...
        'VariableName','road_matches', 'SaveFormat','Array', ...
        'MaxDataPoints','inf', 'Position',[455 420 580 460]);
    add_line(mdl, 'GPS/1', 'Привязка к дороге/1');
    add_line(mdl, 'Привязка к дороге/1', 'Matched GPS/1');
end

set_param(mdl, 'LoadExternalInput', 'on', 'ExternalInput', 'u');
stop_time = t_run(end);
if with_map
    stop_time = max(stop_time, ticks(end)/100);
end
set_param(mdl, 'StopTime', sprintf('%.17g', stop_time));
set_param(mdl, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array');
set_param(mdl, 'SaveTime', 'on', 'TimeSaveName', 'tout');
% модель старая (сохранена в формате ~2015 года) - без этого sim() вернёт
% просто массив времени вместо объекта с .get(...)
set_param(mdl, 'ReturnWorkspaceOutputs', 'on');
if with_map
    % Источники и параметры S-функции остаются доступны при открытии .slx.
    ws = get_param(mdl, 'ModelWorkspace');
    assignin(ws, 'gps_events', gps_events);
    assignin(ws, 'gps_fixes', fixes);
    assignin(ws, 'road_geometry', net);
end
save_system(mdl);

% Явно передаём вход в Simulink из локальной области функции.
simInput = Simulink.SimulationInput(mdl);
simInput = simInput.setVariable('u', u);
simOut = sim(simInput);
if with_map
    log = simOut.get('road_matches');
    matches = log(log(:,1)>0 & [true; diff(log(:,1))~=0], :);
    if ~isequal(matches(:,1), ids)
        error('В журнале Simulink пропущены GPS-измерения.');
    end
end

t_out = simOut.get('tout');
y_out = simOut.get('yout');   % столбцы: r_e(1:3) | v_e(4:6) | ang(7:9)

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
