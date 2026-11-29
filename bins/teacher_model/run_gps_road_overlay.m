function [fig, road_graph] = run_gps_road_overlay(osm_file, data_dir, show_bins)
%RUN_GPS_ROAD_OVERLAY  Поездка по GPS на графе дорог с прогоном модели БИНС1.
%   run_gps_road_overlay() использует карту и запись телефона B из репозитория.
%   run_gps_road_overlay(osm_file, data_dir, true) добавляет линию оценки БИНС.
%   [fig, road_graph] возвращает фигуру и взвешенный дорожный граф.

here = fileparts(mfilename('fullpath'));
bins_dir = fileparts(here);
if nargin < 1 || isempty(osm_file)
    osm_file = fullfile(bins_dir, 'osm_map', 'map.osm');
end
if nargin < 2 || isempty(data_dir)
    data_dir = fullfile(bins_dir, 'data', 'phone_B_phyphox');
end
if nargin < 3
    show_bins = false;
end

% Разрешаем входные пути до перехода в каталог преподавательской модели.
[map_exists, map_info] = fileattrib(osm_file);
if ~map_exists || map_info.directory
    error('Файл карты не найден: %s', osm_file);
end
[data_exists, data_info] = fileattrib(data_dir);
if ~data_exists || ~data_info.directory
    error('Папка записи телефона не найдена: %s', data_dir);
end
osm_file = map_info.Name;
data_dir = data_info.Name;
required_files = {'Accelerometer.csv', 'Gyroscope.csv', ...
    'Linear Accelerometer.csv', 'Location.csv'};
for k = 1:numel(required_files)
    filename = fullfile(data_dir, required_files{k});
    if ~isfile(filename)
        error('Файл записи телефона не найден: %s', filename);
    end
end

% GPS задаёт общую опорную точку для дорог и траектории.
addpath(fullfile(bins_dir, 'osm_map'));
previous_dir = pwd;
restore_dir = onCleanup(@() cd(previous_dir));
cd(here);

step6_prepare_real_data(data_dir, false);
step6_initial_conditions();
[roads, net, fixes, matches] = step6_run_bins(data_dir, false, osm_file);
road_graph = digraph(net.s, net.t, net.len, numel(net.x));
road_graph.Nodes.East = net.x;
road_graph.Nodes.North = net.y;
xy = road_match_line(net, fixes, matches);

fig = figure('Name', 'Маршрут автомобиля по GPS');
ax = axes('Parent', fig);
road_x = [roads.x(roads.s)'; roads.x(roads.t)'; nan(1, numel(roads.s))];
road_y = [roads.y(roads.s)'; roads.y(roads.t)'; nan(1, numel(roads.s))];
plot(ax, road_x(:), road_y(:), 'Color', [0.65 0.65 0.65], ...
    'DisplayName', 'Дороги OpenStreetMap');
hold(ax, 'on');
plot(ax, fixes(:,2), fixes(:,3), '.', 'Color', [0.80 0.38 0.05], ...
    'MarkerSize', 7, 'DisplayName', 'Измерения GPS');
plot(ax, xy(:,1), xy(:,2), 'b.-', 'MarkerSize', 4, 'LineWidth', 1.5, ...
    'DisplayName', 'Путь по дорожному графу');
if show_bins
    result = load('step6_run_bins_result.mat', 'bins_east_aligned', 'bins_north_aligned');
    plot(ax, result.bins_east_aligned, result.bins_north_aligned, 'r-', ...
        'DisplayName', 'Оценка траектории БИНС1');
end
axis(ax, 'equal');
% При сильном дрейфе БИНС поездка остаётся видна в исходном масштабе.
padding = 75;
xlim(ax, [min(fixes(:,2))-padding, max(fixes(:,2))+padding]);
ylim(ax, [min(fixes(:,3))-padding, max(fixes(:,3))+padding]);
grid(ax, 'on');
xlabel(ax, 'Восток, м');
ylabel(ax, 'Север, м');
legend(ax, 'Location', 'best');
title(ax, 'Маршрут автомобиля по GPS и дорожному графу');
text(ax, 0.99, 0.01, '© OpenStreetMap contributors', 'Units', 'normalized', ...
    'HorizontalAlignment', 'right', 'FontSize', 8, 'HandleVisibility', 'off');
saveas(fig, fullfile(bins_dir, 'figs', 'gps_road_overlay.png'));
end
