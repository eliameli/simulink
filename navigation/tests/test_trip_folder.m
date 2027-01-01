function test_trip_folder
folder = tempname;
mkdir(folder);
cleanup = onCleanup(@() rmdir(folder,'s'));
t = (0:0.01:10).';
zero = zeros(size(t));
writeCsv(folder,'Accelerometer.csv','Time_s,X,Y,Z',[t zero zero 9.81+zero]);
writeCsv(folder,'Gyroscope.csv','Time_s,X,Y,Z',[t zero zero zero]);
writeCsv(folder,'Start.txt','Latitude_deg,Longitude_deg',[0 0]);
writeCsv(folder,'Speed.csv','ModelTime_s,Speed_kmh',[(0:5).' 36*ones(6,1)]);
map = fullfile(folder,'new_area.OSM');
fid = fopen(map,'w');
fprintf(fid,['<osm><node id="1" lat="0" lon="0"/><node id="2" lat="0.002" lon="0"/>' ...
    '<way id="3"><nd ref="1"/><nd ref="2"/><tag k="highway" v="residential"/>' ...
    '<tag k="oneway" v="yes"/></way></osm>']);
fclose(fid);
% A CSV must remain usable next to a spreadsheet export.
acc = fullfile(folder,'Accelerometer.csv');
book = fullfile(folder,'Accelerometer.xlsx');
other = fullfile(folder,'Accelerometer.xls');
movefile(acc,fullfile(folder,'backup.csv'));
expectInputError(folder,'nav:MissingInput');
fclose(fopen(book,'w'));
fclose(fopen(other,'w'));
expectInputError(folder,'nav:DuplicateInput');
movefile(fullfile(folder,'backup.csv'),acc);
r = run_trip(folder);
delete(book); delete(other);
assert(strcmp(r.map,map) && strcmp(r.input.source,'speed') && abs(r.path_m-50)<1e-6);
imu = run_trip(folder,'imu');
assert(strcmp(imu.input.source,'imu') && imu.path_m<1e-6);
delete(fullfile(folder,'Speed.csv'));
r = run_trip(folder);
assert(strcmp(r.input.source,'imu') && r.path_m<1e-6);
% Vibration alone should not skip a speed-confirmed initial stop.
vibration = 1.1*sin(2*pi*12*t).*(t<5);
writeCsv(folder,'Accelerometer.csv','Time_s,X,Y,Z',[t vibration zero 9.81+zero]);
writeCsv(folder,'Speed.csv','Time_s,Speed_mps',[t zero]);
still = nav_input(folder);
assert(still.start==5);
writeCsv(folder,'Speed.csv','Time_s,Speed_mps',[t double(t<5)]);
moving = nav_input(folder);
assert(moving.start>5);
writeCsv(folder,'Speed.csv','ModelTime_s,Speed_mps',[t zero]);
relative = nav_input(folder);
assert(relative.start>5);
copyfile(map,fullfile(folder,'other.osm'));
checkError(folder,r.input,'несколько карт');
delete(fullfile(folder,'other.osm'));
delete(map);
checkError(folder,r.input,'нет карты');
disp('Trip folder tests passed.');
end

function checkError(folder,trip,expected)
try
    nav_roads(folder,trip,[]);
catch err
    assert(~isempty(strfind(err.message,expected)));
    return
end
error('Expected a map selection error.');
end

function writeCsv(folder,name,header,rows)
path = fullfile(folder,name);
fid = fopen(path,'w');
fprintf(fid,'%s\n',header);
fclose(fid);
dlmwrite(path,rows,'-append','precision',17,'delimiter',',');
end

function expectInputError(folder,id)
try
    nav_input(folder);
catch ex
    assert(strcmp(ex.identifier,id) && ~isempty(strfind(ex.message,folder)));
    return
end
error('Expected %s',id);
end
