function test_navigation
% Run in MATLAB with the teacher_model directory on the path.
folder = tempname;
mkdir(folder);
cleanup = onCleanup(@() rmdir(folder,'s'));
t = (0:0.01:10).';
zero = zeros(size(t));
a = [t zero zero 9.81+zero];
w = [t zero zero zero];
header = 'Time_s,X,Y,Z';
writeCsv(folder,'Accelerometer',header,a);
writeCsv(folder,'Gyroscope',header,w);
% A default run must never read either of these invalid files.
writeCsv(folder,'Speed','bad',1);
writeCsv(folder,'Location','bad',1);
result = run_navigation(folder);
assert(isempty(result.arc) && max(abs(result.north))<1e-7);
writeCsv(folder,'Speed','ModelTime_s,Speed_kmh',[(0:5).' 36*ones(6,1)]);
result = run_navigation(folder,'speed');
assert(abs(result.north(end)-50)<1e-7 && abs(result.east(end))<1e-7);

% Two independent runs in the same session must reset the tracker.
writeCsv(folder,'Start','StartCSV_s,Latitude_deg,Longitude_deg,Heading_deg',[5 0 0 0]);
fid = fopen(fullfile(folder,'map.osm'),'w');
fprintf(fid,['<osm><node id="1" lat="0" lon="0"/><node id="2" lat="0.002" lon="0"/>' ...
    '<way id="3"><nd ref="1"/><nd ref="2"/><tag k="highway" v="residential"/></way></osm>']);
fclose(fid);
moving = run_navigation(folder,'speed');
stationary = run_navigation(folder);
assert(abs(moving.north(end)-50)<1e-6 && abs(stationary.north(end))<1e-6);
assert(all(stationary.arc==stationary.arc(1)));

if exist('writecell','file') || exist('writecell','builtin')
    book = fullfile(folder,'Trip.xlsx');
    for name = {'Accelerometer','Gyroscope','Start','Speed'}
        file = fullfile(folder,[name{1} '.csv']);
        values = readcell(file);
        writecell(values,book,'Sheet',name{1});
        delete(file);
    end
    excel = run_navigation(folder,'speed');
    assert(isequal(moving.arc,excel.arc) && max(abs(moving.north-excel.north))<1e-6);
end
disp('Navigation tests passed.');
end

function writeCsv(folder,name,header,data)
path = fullfile(folder,[name '.csv']);
fid = fopen(path,'w');
fprintf(fid,'%s\n',header);
fclose(fid);
dlmwrite(path,data,'-append','precision',17,'delimiter',',');
end
