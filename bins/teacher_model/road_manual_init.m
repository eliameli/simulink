% Direct Run in the main model uses IMU speed. Select another recording
% with navigationFolder in the base workspace or use run_navigation.
teacherDir = fileparts(mfilename('fullpath'));
addpath(teacherDir);
binsDir = fileparts(teacherDir);
dataDir = fullfile(binsDir,'data','phone_B_phyphox');
if exist('navigationFolder','var') && ~isempty(navigationFolder)
    dataDir = navigationFolder;
end
navigationTrip = trip_input(dataDir,'imu');
navigationModelInputs
