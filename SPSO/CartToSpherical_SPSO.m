function [solution, segmentTable] = CartToSpherical_SPSO(pathXYZ, ~)
% CARTTOSPHERICAL_SPSO
% Convert a Cartesian path [start; waypoints; end] to SPSO spherical segments.

pathXYZ = double(pathXYZ);

if size(pathXYZ, 2) ~= 3 && size(pathXYZ, 1) == 3
    pathXYZ = pathXYZ';
end

if size(pathXYZ, 2) ~= 3 || size(pathXYZ, 1) < 2
    error('CartToSpherical_SPSO: pathXYZ must be an N x 3 matrix.');
end

segmentCount = size(pathXYZ, 1) - 1;

radius = zeros(1, segmentCount);
elevation = zeros(1, segmentCount);
azimuth = zeros(1, segmentCount);

deltaXList = zeros(segmentCount, 1);
deltaYList = zeros(segmentCount, 1);
deltaZList = zeros(segmentCount, 1);

for segmentIndex = 1:segmentCount
    deltaX = pathXYZ(segmentIndex + 1, 1) - pathXYZ(segmentIndex, 1);
    deltaY = pathXYZ(segmentIndex + 1, 2) - pathXYZ(segmentIndex, 2);
    deltaZ = pathXYZ(segmentIndex + 1, 3) - pathXYZ(segmentIndex, 3);

    distance = sqrt(deltaX^2 + deltaY^2 + deltaZ^2) + eps;

    radius(segmentIndex) = distance;
    elevation(segmentIndex) = asin(deltaZ / distance);
    azimuth(segmentIndex) = atan2(deltaX, deltaY);

    deltaXList(segmentIndex) = deltaX;
    deltaYList(segmentIndex) = deltaY;
    deltaZList(segmentIndex) = deltaZ;
end

solution = struct();
solution.r = radius;
solution.psi = elevation;
solution.phi = azimuth;

segment = (1:segmentCount)';
from_node = segment;
to_node = segment + 1;

x1 = pathXYZ(1:end-1, 1);
y1 = pathXYZ(1:end-1, 2);
z1 = pathXYZ(1:end-1, 3);

x2 = pathXYZ(2:end, 1);
y2 = pathXYZ(2:end, 2);
z2 = pathXYZ(2:end, 3);

r = radius(:);
psi_rad = elevation(:);
phi_rad = azimuth(:);

psi_deg = rad2deg(psi_rad);
phi_deg = rad2deg(phi_rad);

segmentTable = table(segment, from_node, to_node, ...
    x1, y1, z1, x2, y2, z2, ...
    deltaXList, deltaYList, deltaZList, ...
    r, psi_rad, phi_rad, psi_deg, phi_deg, ...
    'VariableNames', {'segment','from_node','to_node', ...
    'x1','y1','z1','x2','y2','z2', ...
    'dx','dy','dz', ...
    'r','psi_rad','phi_rad','psi_deg','phi_deg'});

end
