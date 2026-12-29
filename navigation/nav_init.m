navDir = fileparts(mfilename('fullpath'));
addpath(navDir);
if ~exist('navigationFolder','var') || isempty(navigationFolder) || ~isfolder(navigationFolder)
    selectedFolder = uigetdir(fullfile(navDir,'data'),'Выберите папку поездки');
    assert(~isequal(selectedFolder,0),'Папка поездки не выбрана.');
    navigationFolder = selectedFolder;
end
dataDir = navigationFolder;
navigationTrip = nav_input(dataDir,'auto');
[navigationRoads,navigationTrip] = nav_roads(dataDir,navigationTrip);
navigationVars = trip_variables(navigationTrip,navigationRoads);
acc_in = navigationVars.acc_in;
gyro_in = navigationVars.gyro_in;
gps_speed = navigationVars.gps_speed;
gps_filter_in = navigationVars.gps_filter_in;
r0 = navigationVars.r0;
v0 = navigationVars.v0;
theta0 = navigationVars.theta0;
gamma0 = navigationVars.gamma0;
psi0 = navigationVars.psi0;
b_w = navigationVars.b_w;
roadData = navigationVars.roadData;
roadStart = navigationVars.roadStart;
eastStart = navigationVars.eastStart;
northStart = navigationVars.northStart;
roadStartTime = navigationVars.roadStartTime;
manualStopTime = navigationVars.manualStopTime;
% Metadata for existing plots and post-run comparisons.
t0raw = navigationTrip.start;
lat0 = navigationTrip.pose(1);
lon0 = navigationTrip.pose(2);
C = navigationTrip.rotation;
net = navigationRoads.net;
t = navigationTrip.t;
speed = navigationTrip.speed;
startArc = roadStart(1);
fprintf('Старт %.3f с CSV | дуга %d | скорость %s\n',t0raw,startArc,navigationTrip.source);
