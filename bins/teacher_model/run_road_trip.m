function result = run_road_trip(dataDir, mapFile)
% Запуск текущей модели RoadTracker по записи phyphox и карте OSM.

teacherDir = fileparts(mfilename('fullpath'));
binsDir = fileparts(teacherDir);
addpath(teacherDir, fullfile(binsDir,'osm_map'));

% Получаем абсолютные пути до смены рабочей папки.
assert(isfolder(dataDir), 'Папка поездки не найдена: %s', dataDir);
assert(isfile(mapFile), 'Карта не найдена: %s', mapFile);
[~,dataInfo] = fileattrib(char(dataDir));
[~,mapInfo] = fileattrib(char(mapFile));
dataDir = dataInfo.Name;
mapFile = mapInfo.Name;

required = {'Accelerometer.csv','Gyroscope.csv', ...
            'Linear Accelerometer.csv','Location.csv'};
for k = 1:numel(required)
    assert(isfile(fullfile(dataDir,required{k})), ...
           'В папке записи phyphox отсутствует %s', required{k});
end

mdl = 'road_live_tp0f02a979_9d5c_4857_8b58_11254561da8e';

% В чистой сессии ищем сохранённую модель по имени.
if ~bdIsLoaded(mdl)
    modelFile = which([mdl '.slx']);
    if isempty(modelFile)
        hits = dir(fullfile(binsDir,'**',[mdl '.slx']));
        assert(numel(hits)==1, ...
            'Открой рабочую модель %s.slx один раз, затем повтори вызов.', mdl);
        modelFile = fullfile(hits(1).folder,hits(1).name);
    end
    load_system(modelFile);
end
assert(strcmp(get_param(mdl,'SimulationStatus'),'stopped'), ...
       'Перед запуском останови текущую симуляцию.');

% Подготовка именно выбранной поездки.
prepareTrip(dataDir);
timing = load(fullfile(dataDir,'prepared','step6_initial_conditions.mat'), ...
              't_run');
stopTime = ceil(timing.t_run(end));

% Текущий InitFcn модели читает tripCfg из base workspace.
cfg = struct('dataDir',dataDir, 'mapFile',mapFile, ...
             'headingCorrectionDeg',0);
assignin('base','tripCfg',cfg);

% Update выполняет InitFcn. Так получаем момент старта даже в чистой
% сессии, когда roadStartTime, fixes и roadStart ещё не существовали.
set_param(mdl,'SimulationCommand','update');
startTime = evalin('base','roadStartTime');
fixes = evalin('base','fixes');
start = evalin('base','roadStart');

% 1. Короткий прогон: курс БИНС с нулевой поправкой.
zeroOut = sim(mdl,'SrcWorkspace','base', ...
              'StopTime',sprintf('%.12g',startTime), ...
              'ReturnWorkspaceOutputs','on');

before = fixes(fixes(:,1)<=startTime,:);
r = courseResidual(zeroOut,before);
assert(numel(r)>=3, ...
    'До автостарта только %d пригодных GPS-шагов для курса; требуется 3.', ...
    numel(r));

center = atan2d(sum(sind(r)),sum(cosd(r)));
wrap = @(x) mod(x+180,360)-180;
cfg.headingCorrectionDeg = wrap(center + median(wrap(r-center)));
assignin('base','tripCfg',cfg);

% 2. Полный прогон с вычисленным углом.
out = sim(mdl,'SrcWorkspace','base', ...
          'StopTime',num2str(stopTime), ...
          'ReturnWorkspaceOutputs','on');

% Ошибка курса на GPS-шагax после старта.
after = fixes(fixes(:,1)>=startTime,:);
checkResidual = courseResidual(out,after);
medianCourseError = NaN;
if ~isempty(checkResidual)
    medianCourseError = median(abs(checkResidual));
end

% Ошибка положения в моменты GPS-измерений.
e = out.get('roadEastLog');
n = out.get('roadNorthLog');
inRun = fixes(:,1)>=startTime & ...
        fixes(:,1)<=min(e.Time(end),n.Time(end));
f = fixes(inRun,:);
assert(~isempty(f),'После старта нет GPS-точек для сравнения траекторий.');

east = interp1(e.Time(:),double(e.Data(:)),f(:,1));
north = interp1(n.Time(:),double(n.Data(:)),f(:,1));
err = hypot(east-f(:,2),north-f(:,3));

result.config = cfg;
result.startTime_s = startTime;
result.startArc = start(1);
result.startOffset_m = start(2);
result.calibrationSteps = numel(r);
result.validationSteps = numel(checkResidual);
result.medianCourseError_deg = medianCourseError;
result.lastGPS_s = f(end,1);
result.finalError_m = err(end);
result.maxErrorSinceStart_m = max(err);
result.maxAfter565_m = NaN;
late = f(:,1)>=565;
if any(late)
    result.maxAfter565_m = max(err(late));
end
result.out = out;

fprintf('\nСтарт %.1f с | ребро %.0f | смещение %.3f м\n', ...
        startTime,start(1),start(2));
fprintf('Поправка с нуля %.3f° | GPS-шагов для оценки %d\n', ...
        cfg.headingCorrectionDeg,numel(r));
fprintf('После старта: GPS-шагов для курса %d | медианная ошибка %.3f°\n', ...
        numel(checkResidual),medianCourseError);
fprintf('В %.1f с ошибка %.3f м | максимум с момента старта %.3f м\n', ...
        result.lastGPS_s,result.finalError_m,result.maxErrorSinceStart_m);
if any(late)
    fprintf('Контрольная метрика после 565 с: %.3f м\n',result.maxAfter565_m);
end
end


function r = courseResidual(out,f)
% Разность курса GPS и БИНС на пригодных шагах между соседними точками.
if size(f,1)<2
    r = zeros(0,1);
    return
end

a = out.get('ang_try');
tb = a.Time(:);
ang = squeeze(a.Data);
if size(ang,1)~=numel(tb)
    ang = ang.';
end
assert(size(ang,1)==numel(tb) && size(ang,2)>=2, ...
       'Не удалось прочитать вторую компоненту ang_try.');

dt = diff(f(:,1));
dE = diff(f(:,2));
dN = diff(f(:,3));
ds = hypot(dE,dN);
tm = f(1:end-1,1)+dt/2;

binsDeg = rad2deg(interp1(tb,unwrap(-ang(:,2)),tm,'linear'));
gpsDeg = atan2d(dE,dN);
good = dt>0 & dt<=2.5 & ds>=10 & ds<=55*dt+10 & ...
       f(1:end-1,4)>=5 & f(2:end,4)>=5 & ...
       f(1:end-1,6)<=8 & f(2:end,6)<=8 & isfinite(binsDeg);

r = mod(gpsDeg(good)-binsDeg(good)+180,360)-180;
end


function prepareTrip(dataDir)
% Функции step6 пишут файлы в текущую папку. Готовим во временной
% папке, затем переносим в prepared только готовый файл входов модели.
prepared = fullfile(dataDir,'prepared');
if ~isfolder(prepared), mkdir(prepared); end

stage = tempname(prepared);
work = fullfile(stage,'work');
mkdir(work);
oldDir = pwd;
cleanup = onCleanup(@() finishPreparation(oldDir,stage)); %#ok<NASGU>

cd(work);
step6_prepare_real_data(dataDir,false);
step6_initial_conditions();

name = 'step6_initial_conditions.mat';
[ok,msg] = movefile(fullfile(work,name),fullfile(prepared,name),'f');
assert(ok,'Не удалось сохранить подготовленные данные: %s',msg);
end


function finishPreparation(oldDir,stage)
cd(oldDir);
if isfolder(stage), rmdir(stage,'s'); end
end