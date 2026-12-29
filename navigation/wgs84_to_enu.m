function [east, north] = wgs84_to_enu(lat, lon, h, lat0, lon0, h0)
% Долгота и широта в градусах, высота и результат в метрах.
[x, y, z] = ecef(lat, lon, h);
[x0, y0, z0] = ecef(lat0, lon0, h0);
dx = x - x0;
dy = y - y0;
dz = z - z0;
east = -sind(lon0).*dx + cosd(lon0).*dy;
north = -sind(lat0).*(cosd(lon0).*dx + sind(lon0).*dy) + cosd(lat0).*dz;
end

function [x, y, z] = ecef(lat, lon, h)
a = 6378137;
f = 1/298.257223563;
e2 = f*(2-f);
N = a ./ sqrt(1 - e2*sind(lat).^2);
x = (N+h).*cosd(lat).*cosd(lon);
y = (N+h).*cosd(lat).*sind(lon);
z = (N*(1-e2)+h).*sind(lat);
end
