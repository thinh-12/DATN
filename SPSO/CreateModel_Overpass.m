function model = CreateModel_Overpass(overpassFile, opts)
%CREATEMODEL_OVERPASS Build a planner model from Overpass building data.
%
% This is an input-model adapter. It keeps the downstream project contract:
%   model.H        : terrain/elevation raster used by existing code
%   model.threats  : [xc yc zc R x_min y_min x_max y_max]
%
% Overpass does not provide terrain elevation. This model therefore uses a
% flat ground plane H = 0 and building heights from loadThreatsFromOverpass.

baseDir = fileparts(mfilename('fullpath'));

if nargin < 1 || isempty(overpassFile)
    overpassFile = fullfile(baseDir, 'export.geojson');
end

if nargin < 2 || isempty(opts)
    opts = struct( ...
        'ThreatRadiusMargin', 10, ...
        'FloorHeight', 3.3, ...
        'DefaultHeight', 20, ...
        'MapPadding', 50, ...
        'ZMax', 50, ...
        'Verbose', true);
end

[threats, meta] = loadThreatsFromOverpass(overpassFile, opts);

if isempty(threats)
    error('CreateModel_Overpass:NoThreats', ...
        'No threats were created from Overpass file: %s', overpassFile);
end

mapPadding = double(opts.MapPadding);

% Dich threats ve mien toa do duong de tuong thich voi chi so map/H.
minX = min(threats(:, 5));
minY = min(threats(:, 6));

dx = max(0, 1 + mapPadding - minX);
dy = max(0, 1 + mapPadding - minY);
%%
if dx == 0 && dy == 0
    meta.localShift = [0 0];
else
    xCols = [1 5 7];
    yCols = [2 6 8];
    threats(:, xCols) = threats(:, xCols) + dx;
    threats(:, yCols) = threats(:, yCols) + dy;

    for i = 1:numel(meta.entries)
        meta.entries(i).centroid = meta.entries(i).centroid + [dx dy];
        meta.entries(i).bbox = meta.entries(i).bbox + [dx dy dx dy];
        meta.entries(i).xy = meta.entries(i).xy + [dx dy];
    end

    meta.localShift = [dx dy];
end
%%
MAPSIZE_X = max(10, ceil(max(threats(:, 7)) + mapPadding));
MAPSIZE_Y = max(10, ceil(max(threats(:, 8)) + mapPadding));

H = zeros(MAPSIZE_Y, MAPSIZE_X);
[X, Y] = meshgrid(1:MAPSIZE_X, 1:MAPSIZE_Y);

xmin = 1;
xmax = MAPSIZE_X;
ymin = 1;
ymax = MAPSIZE_Y;
zmin = 10;
zmax = 40;

model = struct();
model.threats = threats;
model.nThreats = size(threats, 1);

model.xmin = xmin;
model.xmax = xmax;
model.ymin = ymin;
model.ymax = ymax;
model.zmin = zmin;
model.zmax = zmax;
model.dijkstra_min_rel_z = zmin;
model.dijkstra_corridor = 100;
model.dijkstra_threat_boundary_clearance = 10;
model.dijkstra_merge_distance = 1;
model.dijkstra_vertical_intermediate_count = 5;
model.dijkstra_vertical_level_count = 5;
model.dijkstra_use_bidirectional = true;
model.dijkstra_verbose = true;

model.drone_size = 1;
model.danger_dist = 10 * model.drone_size;
model.collision_margin = model.drone_size;
model.danger_margin = max(model.drone_size + model.danger_dist, 20);

model.MaxIt = 1000;
model.IT = model.MaxIt;
model.spso_w = 1;
model.spso_wdamp = 0.98;
model.spso_c1 = 3;
model.spso_c2 = 1;
model.spso_npop = 1000;

model.MAPSIZE_X = MAPSIZE_X;
model.MAPSIZE_Y = MAPSIZE_Y;
model.X = X;
model.Y = Y;
model.H = H;

model.input_z_is_relative = true;
model.environment_source = 'overpass';
model.overpass_file = overpassFile;
model.overpass_meta = meta;
model.overpass_flat_ground = true;
model.overpass_map_padding = mapPadding;

% Keep GUI labels and downstream diagnostics explicit about the missing DEM.
model.terrain_note = 'Overpass model uses flat ground H = 0; no DEM terrain is included.';

end
