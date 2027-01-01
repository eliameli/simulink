function trip = nav_input(folder, speedSource, forward)
% One clock in seconds, SI units, x forward, y up, z right.
if nargin < 2, speedSource = 'auto'; end
if nargin < 3, forward = [0 1 0]; end
assert(isfolder(folder),'Нет папки поездки: %s',folder);
[ha,A] = source(folder,'Accelerometer');
[hw,W] = source(folder,'Gyroscope');
[ta,a] = axesData(ha,A,'m/s^2');
[tw,w] = axesData(hw,W,'rad/s');
if any(strcmp(ha,'seconds_elapsed')) && median(sqrt(sum(a.^2,2))) < 3
    % Sensor Logger on iOS exports linear acceleration separately.
    [hr,R] = source(folder,'AccelerometerUncalibrated');
    [ta,a] = axesData(hr,R,'g');
    a = -9.80665*a;
end
[ta,a] = ordered(ta,a,'Accelerometer',0.25);
[tw,w] = ordered(tw,w,'Gyroscope',0.25);
first = max(ta(1),tw(1));
last = min(ta(end),tw(end));
assert(last-first>5.1,'Нужно пять секунд покоя и данные движения.');
[hs,S] = source(folder,'Start',true);
trip.pose = [];
if ~isempty(hs)
    assert(size(S,1)==1,'В Start нужна одна строка.');
    trip.pose = [column(hs,S,{'Latitude_deg'}),column(hs,S,{'Longitude_deg'})];
    assert(all(isfinite(trip.pose)) && abs(trip.pose(1))<=90 && ...
        abs(trip.pose(2))<=180,'Проверьте широту и долготу в Start.');
end

trip.source = lower(char(speedSource));
trip.heading = 0;

if strcmp(trip.source,'auto')
    [hv,V] = source(folder,'Speed',true);
    if isempty(hv)
        trip.source = 'imu';
    else
        trip.source = 'speed';
    end
elseif strcmp(trip.source,'speed')
    [hv,V] = source(folder,'Speed');
end
relative = false;
tv = []; v = [];
if strcmp(trip.source,'speed')
    relative = any(strcmpi(hv,'ModelTime_s'));
    if relative
        tv = column(hv,V,{'ModelTime_s'});
    else
        tv = column(hv,V,{'Time_s','Time (s)','seconds_elapsed'});
    end
    v = column(hv,V,{'Speed_mps','Velocity (m/s)','Speed_kmh'});
    if any(strcmpi(hv,'Speed_kmh')), v = v/3.6; end
    [tv,v] = ordered(tv,v,'Speed',3);
end

% The given position must refer to the first quiet interval.
start = first+5;
while start<=last-0.1
    wa = a(ta>=start-5 & ta<=start,:);
    ww = w(tw>=start-5 & tw<=start,:);
    % Only sensor-clock speed can confirm rest before the model starts.
    stopped = false;
    if ~relative && ~isempty(tv)
        mask = tv>=start-5 & tv<=start;
        ts = tv(mask);
        stopped = numel(ts)>=3 && ts(end)-ts(1)>=2 && all(v(mask)<=0.2);
    end
    if isQuiet(wa,ww,stopped), break; end
    start = start+0.5;
end
assert(start<=last-0.1,'Нет 5 секунд покоя. Проверьте начало записи.');
a0 = a(ta>=start-5 & ta<=start,:);
w0 = w(tw>=start-5 & tw<=start,:);
gravity = norm(mean(a0,1));
assert(isQuiet(a0,w0,stopped), ...
       'Проверьте единицы и крепление. Нужно 5 секунд покоя.');
up = mean(a0,1)/gravity;
forward = forward(:).';
forward = forward - dot(forward,up)*up;
assert(norm(forward)>0.05,'Ось вперёд почти вертикальна. Задайте ось крепления.');
forward = forward/norm(forward);
C = [forward(:), up(:), cross(forward,up).'];
t = (0:0.01:last-start).';
trip.t = t;
trip.rotation = C;
trip.start = start;
trip.acc = interp1(ta,a,start+t)*C;
trip.gyro = interp1(tw,w,start+t)*C;
trip.bias = mean(w0,1)*C;
trip.restNoise = [norm(std(a0)),norm(std(w0))];
if strcmp(trip.source,'imu')
    [trip.speed,trip.course] = inertial(trip,gravity);
elseif strcmp(trip.source,'speed')
    if ~relative, tv = tv-start; end
    assert(all(v>=0) && tv(1)<=0.1 && tv(end)>=t(end)-3, ...
        'Проверьте начало, конец и знак скорости.');
    trip.speed = zeros(size(t));
    available = t>=tv(1);
    trip.speed(available) = interp1(tv,v,min(t(available),tv(end)),'previous');
    [~,trip.course] = inertial(trip,gravity);
else
    error('Выберите auto, imu или speed.');
end
assert(all(isfinite(trip.speed)),'Нечисловая скорость.');
end

function yes = isQuiet(a,w,stopped)
g = norm(mean(a,1));
noise = norm(std(a));
quietAcc = noise<0.6;
if stopped && ~quietAcc && noise<1
    % Check stability after averaging out high-frequency vibration over 0.25 s.
    smooth = movmean(a,max(1,round(size(a,1)/20)),1);
    quietAcc = norm(std(smooth))<0.15;
end
yes = g>8 && g<12 && quietAcc && ...
    norm(std(w))<0.025 && norm(mean(w,1))<0.05;
end

function [speed,course] = inertial(trip,g)
% Forward-only estimate. Initial velocity is zero, no GPS or wheel input.
w = trip.gyro-trip.bias;
angles = [0;-trip.heading*pi/180;0];
pitch = zeros(size(trip.t));
roll = zeros(size(trip.t));
course = zeros(size(trip.t));
course(1) = -angles(2);

for k = 2:numel(trip.t)
    dt = trip.t(k)-trip.t(k-1);
    rate = (w(k-1,:)+w(k,:))/2;
    mid = angles + dt/2*f_turning_by_Euler(angles,rate);
    angles = angles + dt*f_turning_by_Euler(mid,rate);
    assert(abs(angles(1))<1.5,'Слишком большой тангаж. Проверьте крепление телефона.');
    course(k) = -angles(2);
    pitch(k) = angles(1);
    roll(k) = angles(3);
end
if strcmp(trip.source,'speed')
    speed = [];
    return
end
% Offline estimation, vehicle assumed to move forward without sideslip.
% Project gravity out along the vehicle axes before averaging.
along = trip.acc(:,1)-g*sin(pitch);
lateral = trip.acc(:,3)+g*cos(pitch).*sin(roll);
idx = (1:10:numel(along)).';
n = numel(idx);
if n<7
    speed = max(0,cumtrapz(trip.t,along));
    return
end
% A three-second quiet interval suggests a stop. A smooth road can
% also look quiet, so these are weighted observations.
span = min(301,numel(along));
accNoise = sqrt(sum(movvar(trip.acc,span,1,1),2));
gyroRms = sqrt(movmean(sum(w.^2,2),span));
limits = min([0.25 0.015],max([0.10 0.004],1.25*trip.restNoise));
quiet = accNoise(idx)<limits(1) & gyroRms(idx)<limits(2);
ax = movmean(along,11);
ax = (ax(idx(1:end-1))+ax(idx(2:end)))/2;
yawRate = movmean(gradient(course,0.01),min(101,numel(along)));
side = movmean(lateral,min(101,numel(along)));
side = side(idx);

% Sparse least squares at 10 Hz. Differences suppress slowly varying
% tilt bias. Across turns use changes of a_side = yawRate * speed.
I = speye(n);
D = (I(2:end,:)-I(1:end-1,:))/0.1;
Y = spdiags(yawRate(idx),0,n,n);
turn = Y(6:end,:)-Y(1:end-5,:);
% Relative weights in SI units, shared by all recordings.
H = [D(2:end,:)-D(1:end-1,:); 0.02*D; 0.1*turn; ...
     spdiags(double(quiet),0,n,n); 0.0003*I; 10*I(1,:)];
obs = [diff(ax); 0.02*ax; 0.1*(side(6:end)-side(1:end-5)); zeros(2*n+1,1)];
estimate = H \ obs;
speed = interp1(trip.t(idx),max(0,estimate),min(trip.t,trip.t(idx(end))));
speed(1) = 0;
end

function [t,y] = ordered(t,y,label,maxGap)
assert(all(isfinite([t(:);y(:)])) && all(diff(t)>=0), ...
    '%s: пропуск, неверное число или сброс времени.',label);
[t,idx] = unique(t,'last');
y = y(idx,:);
assert(numel(t)>=2 && max(diff(t))<=maxGap, ...
    '%s: недостаточно данных или разрыв более %.2f с.',label,maxGap);
end

function [t,v] = axesData(h,D,units)
t = column(h,D,{'Time (s)','Time_s','seconds_elapsed'});
v = zeros(numel(t),3);
for k = 1:3
    axis = char('X'+k-1);
    v(:,k) = column(h,D,{axis,[axis ' (' units ')'], ...
        strrep([axis ' (' units ')'],'^2','²')});
end
end

function x = column(h,D,names)
idx = find(ismember(lowerCell(h),lowerCell(names)));
assert(isscalar(idx),'Нужен один столбец из списка %s',strjoin(names,', '));
x = D(:,idx);
end

function c = lowerCell(c)
c = cellfun(@lower,c,'UniformOutput',false);
end

function [h,D] = source(folder,name,optional)
files = dir(folder);
paths = {files(~[files.isdir]).name};
candidates = {[name '.csv'], [name '.xlsx'], [name '.xls']};
if strcmp(name,'Start'), candidates{end+1}='Start.txt'; end
matches = paths(ismember(lowerCell(paths),lowerCell(candidates)));
csv = strcmpi(matches,candidates{1});
if numel(matches)>1 && nnz(csv)==1 && ~strcmp(name,'Start')
    warning('nav:PreferCSV','В %s выбран %s. Пропущены %s.', ...
        folder,matches{csv},strjoin(matches(~csv),', '));
    matches = matches(csv);
end
sheet = 1;
if isempty(matches)
    books = paths(ismember(lowerCell(paths),{'trip.xlsx','trip.xls'}));
    assert(numel(books)<=1,'Оставьте одну книгу Trip.xlsx или Trip.xls.');
    if ~isempty(books)
        sheets = cellstr(sheetnames(fullfile(folder,books{1})));
        idx = find(strcmpi(sheets,name),1);
        if ~isempty(idx)
            matches = books;
            sheet = sheets{idx};
        end
    end
end
if isempty(matches) && nargin==3 && optional
    h = {}; D = []; return
end
if isempty(matches)
    error('nav:MissingInput', ...
        'В папке %s не найден %s. Выберите папку самой поездки. Файлы в папке [%s].', ...
        folder,strjoin(candidates,' или '),strjoin(paths,', '));
elseif numel(matches)>1
    error('nav:DuplicateInput','В папке %s оставьте один из файлов [%s].', ...
        folder,strjoin(matches,', '));
end
path = fullfile(folder,matches{1});
[~,~,ext] = fileparts(path);
if any(strcmpi(ext,{'.xls','.xlsx'}))
    cells = readcell(path,'Sheet',sheet);
    if size(cells,1)<=1 && nargin==3 && optional && ischar(sheet)
        h = {}; D = []; return
    end
    assert(size(cells,1)>1,'Пустой лист в %s',path);
    h = cellstr(string(cells(1,:)));
    values = cells(2:end,:);
    numeric = cellfun(@(v) isnumeric(v) && isscalar(v),values);
    D = nan(size(values));
    if any(numeric(:))
        D(numeric) = cell2mat(values(numeric));
    end
    if any(~numeric(:))
        D(~numeric) = str2double(strrep(string(values(~numeric)),',','.'));
    end
else
    fid = fopen(path,'rt');
    assert(fid>=0,'Не удалось открыть %s',path);
    cleanup = onCleanup(@() fclose(fid));
    line = strrep(fgetl(fid),'"','');
    sep = ',';
    if any(line==';'), sep = ';'; end
    h = strsplit(line,sep);
    h{1} = regexprep(h{1},'^[^a-zA-Z]+','');
    input = fid;
    if sep==';'
        input = strrep(fread(fid,Inf,'*char').',',','.');
    end
    raw = textscan(input,repmat('%q',1,numel(h)),'Delimiter',sep);
    D = str2double([raw{:}]);
end
h = strtrim(h);
assert(~isempty(D),'Пустой файл %s',path);
end
