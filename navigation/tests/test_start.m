function test_start
% A two-way road and a bend to the east at its northern end.
folder = tempname;
mkdir(folder);
cleanup = onCleanup(@() rmdir(folder,'s'));
fid = fopen(fullfile(folder,'map.osm'),'w');
fprintf(fid,['<osm><node id="1" lat="-0.002" lon="0"/>' ...
    '<node id="2" lat="0.00045" lon="0"/>' ...
    '<node id="3" lat="0.00045" lon="0.002"/>' ...
    '<way id="4"><nd ref="1"/><nd ref="2"/><nd ref="3"/>' ...
    '<tag k="highway" v="residential"/></way></osm>']);
fclose(fid);
trip.pose = [0 0.00008]; % about 8.91 m east of the road
trip.t = (0:0.01:4).';
trip.course = zeros(size(trip.t));
trip.speed = 5*ones(size(trip.t));
roads = nav_roads(folder,trip,[]);
assert(size(roads.candidates,1)==2 && roads.ambiguous);
assert(norm(roads.origin)>8 && norm(roads.origin)<=10);

trip.t = (0:0.01:30).';
trip.speed = 5*ones(size(trip.t));
trip.course = min(1,max(0,(trip.t-9)/2))*pi/2;
[roads,resolved] = nav_roads(folder,trip,[]);
assert(~roads.ambiguous && abs(resolved.heading)<0.01);
assert(all(roads.candidates(:,4)<=10+1e-8));
trip.pose(2) = 9.99/6378137*180/pi;
near = nav_roads(folder,trip,[]);
assert(norm(near.origin)>9.98 && norm(near.origin)<=10);
trip.pose(2) = 0.0001; % 11.13 m east
try
    nav_roads(folder,trip,[]);
    error('Accepted a point outside the disk.');
catch ex
    assert(~isempty(strfind(ex.message,'10 м')));
end
% A degree-two split on a straight one-way road is one choice.
trip.pose = [0 0];
trip.course(:) = 0;
for fork = [false true]
    fid = fopen(fullfile(folder,'map.osm'),'w');
    fprintf(fid,['<osm><node id="1" lat="-0.002" lon="0"/>' ...
        '<node id="2" lat="0" lon="0"/><node id="3" lat="0.002" lon="0"/>' ...
        '<node id="4" lat="0.002" lon="0.00001"/>' ...
        '<way id="5"><nd ref="1"/><nd ref="2"/><nd ref="3"/>' ...
        '<tag k="highway" v="residential"/><tag k="oneway" v="yes"/></way>']);
    if fork
        fprintf(fid,['<way id="6"><nd ref="2"/><nd ref="4"/>' ...
            '<tag k="highway" v="residential"/><tag k="oneway" v="yes"/></way>']);
    end
    fprintf(fid,'</osm>');
    fclose(fid);
    roads = nav_roads(folder,trip,[]);
    assert(roads.ambiguous==fork && size(roads.candidates,1)==2+fork);
end
% Only the southbound dead end remains in range. A long drive cannot
% be explained by that short road, even though its start is unambiguous.
fid = fopen(fullfile(folder,'map.osm'),'w');
fprintf(fid,['<osm><node id="1" lat="0" lon="0"/>' ...
    '<node id="2" lat="-0.00015" lon="0"/>' ...
    '<way id="3"><nd ref="1"/><nd ref="2"/><tag k="highway" v="residential"/>' ...
    '<tag k="oneway" v="yes"/></way></osm>']);
fclose(fid);
roads = nav_roads(folder,trip,[]);
assert(~roads.ambiguous && roads.poorFit);
disp('Start tests passed.');
end
