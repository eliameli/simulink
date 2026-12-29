% Reproduce the historical bus test using its measured GPS speed.
teacherDir = fileparts(mfilename('fullpath'));
addpath(teacherDir);
binsDir = fileparts(teacherDir);
dataDir = fullfile(binsDir,'data','bus_247');
navigationTrip = trip_input(dataDir,'speed');
navigationModelInputs
