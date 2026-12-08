% Запуск копии модели на записи автобуса. Время в CSV — часы записи.
busDir = fileparts(mfilename('fullpath'));
addpath(busDir,fullfile(fileparts(busDir),'osm_map'));
bus247_init
busModel = 'vehicle_road_navigation_bus247';
load_system(fullfile(busDir,[busModel '.slx']));
busOut = sim(busModel,'ReturnWorkspaceOutputs','on');
eBus = busOut.get('roadEastLog');
nBus = busOut.get('roadNorthLog');
aBus = busOut.get('roadArcLog');
assert(isequal(eBus.Time,nBus.Time,aBus.Time),'Журналы имеют разные шкалы времени.');
busTime = eBus.Time(:);
busE = double(eBus.Data(:)); busN = double(nBus.Data(:));
assert(busTime(end)>=manualStopTime-0.11 && all(isfinite([busE;busN])), ...
    'Неполный прогон или нечисловые координаты.');
referenceFile = fullfile(dataDir,'reference','Location.csv');
if ~isfile(referenceFile)
    fprintf('Прогон завершён. Для сравнения с GPS добавьте reference/Location.csv.\n');
    return
end
L = readtable(referenceFile,'VariableNamingRule','preserve');
tl = L.("Time (s)");
busAccuracy = L.("Horizontal Accuracy (m)");
busMask = isfinite(tl) & tl>=t0raw & tl<=t0raw+busTime(end) ...
    & busAccuracy>=0 & busAccuracy<20 & isfinite(L.("Latitude (°)")) ...
    & isfinite(L.("Longitude (°)"));
busRows = find(busMask);
[busGT,busIdx] = unique(tl(busRows)-t0raw,'last'); busRows=busRows(busIdx);
assert(~isempty(busGT),'Нет GPS-точек для оценки.');
busLat = L.("Latitude (°)"); busLon = L.("Longitude (°)");
[busGE,busGN] = wgs84_to_enu(busLat(busRows),busLon(busRows),0,lat0,lon0,0);
busError = hypot(interp1(busTime,busE,busGT)-busGE,interp1(busTime,busN,busGT)-busGN);
busSummary = table(numel(busGT),busError(end),median(busError),max(busError), ...
    sqrt(mean(busError.^2)),'VariableNames',{'Count','Final_m','Median_m','Max_m','RMSE_m'});
disp(busSummary)
busReference = readtable(fullfile(dataDir,'independent_reference.csv'));
if numel(busTime)==height(busReference) && max(abs(busReference.Time_s-busTime))<1e-6
    busDiff = hypot(busE-busReference.East_m,busN-busReference.North_m);
    fprintf('Контрольный расчёт: различий дуги %d; максимум разности координат %.3f м\n', ...
        nnz(double(aBus.Data(:))~=busReference.Arc),max(busDiff));
end
figure('Name','bus 247 — контроль маршрута');
plot(busE,busN,'b-',busGE,busGN,'k.'); axis equal; grid on
xlabel('Восток, м'); ylabel('Север, м'); legend('RoadTracker','GPS для оценки');
save(fullfile(dataDir,'bus247_simulink_result.mat'),'busOut','busSummary','busGT','busError');
