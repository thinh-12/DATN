function [threats, meta] = loadThreatsFromOverpass(filePath, opts)
%LOADTHREATSFROMOVERPASS Doc GeoJSON building va doi thanh threats.
%
% Ten file/function giu nguyen de code cu van goi duoc.
% Dau vao chi la GeoJSON FeatureCollection.
%
% Output threats:
%   [xc yc zc R x_min y_min x_max y_max]

if nargin < 1 || isempty(filePath)
    filePath = fullfile(fileparts(mfilename('fullpath')), 'export.geojson');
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

opts.ThreatRadiusMargin = max(0, double(opts.ThreatRadiusMargin));
opts.FloorHeight = max(eps, double(opts.FloorHeight));
opts.DefaultHeight = max(eps, double(opts.DefaultHeight));

heightByType = struct();
heightByType.house = 12;
heightByType.detached = 12;
heightByType.terrace = 12;
heightByType.residential = 30;
heightByType.apartments = 100;
heightByType.commercial = 50;
heightByType.retail = 40;
heightByType.school = 15;
heightByType.university = 25;
heightByType.hospital = 35;
heightByType.warehouse = 15;
heightByType.train_station = 20;
heightByType.roof = 5;
heightByType.yes = opts.DefaultHeight;
heightByType.unknown = opts.DefaultHeight;

if ~isfile(filePath)
    error('loadThreatsFromOverpass:FileNotFound', ...
        'Cannot find GeoJSON file: %s', filePath);
end

data = jsondecode(fileread(filePath));
features = data.features;

ringList = cell(numel(features), 1);
buildingTypeList = cell(numel(features), 1);
heightTextList = cell(numel(features), 1);
levelsTextList = cell(numel(features), 1);
sourceIndexList = zeros(numel(features), 1);
sourceIdList = cell(numel(features), 1);
nameList = cell(numel(features), 1);

allLonLat = zeros(0, 2);
buildingCount = 0;

stats = struct();
stats.buildingObjectsRead = 0;
stats.buildingPolygonsRead = 0;
stats.threatsCreated = 0;
stats.withHeight = 0;
stats.withLevels = 0;
stats.withDefaultHeight = 0;
stats.skippedNoBuildingTag = 0;
stats.skippedInvalidPolygon = 0;
stats.threatRadiusMargin = opts.ThreatRadiusMargin;
stats.floorHeight = opts.FloorHeight;
stats.defaultHeight = opts.DefaultHeight;

% 1) Doc GeoJSON: moi feature building lay footprint lon/lat va thong tin z.
for i = 1:numel(features)
    props = features(i).properties;
    propNames = fieldnames(props);

    if ~any(strcmp(propNames, 'building')) || isempty(props.building)
        stats.skippedNoBuildingTag = stats.skippedNoBuildingTag + 1;
        continue;
    end

    featureNames = fieldnames(features(i));
    if ~any(strcmp(featureNames, 'geometry'))
        stats.skippedInvalidPolygon = stats.skippedInvalidPolygon + 1;
        continue;
    end

    geometryNames = fieldnames(features(i).geometry);
    if ~any(strcmp(geometryNames, 'type')) || ~strcmpi(char(string(features(i).geometry.type)), 'Polygon')
        stats.skippedInvalidPolygon = stats.skippedInvalidPolygon + 1;
        continue;
    end

    coords = features(i).geometry.coordinates;
    if iscell(coords)
        ring = coords{1};
        if iscell(ring)
            ring = ring{1};
        end
    elseif isnumeric(coords) && ndims(coords) == 3 && size(coords, 3) >= 2
        ring = squeeze(coords(1, :, 1:2));
    else
        ring = coords;
    end
    %%
    if size(ring, 2) < 2 && size(ring, 1) == 2
        ring = ring';
    end

    ring = double(ring(:, 1:2));
    ring = ring(all(isfinite(ring), 2), :);

    if size(ring, 1) >= 2 && norm(ring(1, :) - ring(end, :)) < 1e-9
        ring = ring(1:end-1, :);
    end

    if size(ring, 1) < 3
        stats.skippedInvalidPolygon = stats.skippedInvalidPolygon + 1;
        continue;
    end
    %%
    buildingType = char(string(props.building));
    heightText = '';
    levelsText = '';
    sourceId = sprintf('feature/%d', i);
    name = '';

    if any(strcmp(propNames, 'height'))
        heightText = char(string(props.height));
    end

    for p = 1:numel(propNames)
        propName = propNames{p};
        simpleName = lower(regexprep(propName, '[^a-z0-9]', ''));

        if contains(simpleName, 'building') && contains(simpleName, 'levels')
            levelsText = char(string(props.(propName)));
        end
        if strcmp(simpleName, 'id') || strcmp(simpleName, 'xid')
            sourceId = char(string(props.(propName)));
        end
        if strcmp(simpleName, 'name')
            name = char(string(props.(propName)));
        end
    end

    buildingCount = buildingCount + 1;
    sourceIndexList(buildingCount) = i;
    sourceIdList{buildingCount} = sourceId;
    nameList{buildingCount} = name;
    buildingTypeList{buildingCount} = buildingType;
    heightTextList{buildingCount} = heightText;
    levelsTextList{buildingCount} = levelsText;
    ringList{buildingCount} = ring;
    allLonLat = [allLonLat; ring]; %#ok<AGROW>
end

if buildingCount == 0 || isempty(allLonLat)
    error('loadThreatsFromOverpass:NoCoordinates', ...
        'No valid building coordinates were found in %s.', filePath);
end

ringList = ringList(1:buildingCount);
buildingTypeList = buildingTypeList(1:buildingCount);
heightTextList = heightTextList(1:buildingCount);
levelsTextList = levelsTextList(1:buildingCount);
sourceIndexList = sourceIndexList(1:buildingCount);
sourceIdList = sourceIdList(1:buildingCount);
nameList = nameList(1:buildingCount);

stats.buildingObjectsRead = buildingCount;
stats.buildingPolygonsRead = buildingCount;

% 2) Doi lon/lat sang toa do met cuc bo. Goc luon la min lon/min lat.
minLon = min(allLonLat(:, 1));
maxLon = max(allLonLat(:, 1));
minLat = min(allLonLat(:, 2));
maxLat = max(allLonLat(:, 2));
lon0 = minLon;
lat0 = minLat;

% 3) Doi moi footprint thanh threat dang hinh tron bao quanh building.
threatRows = zeros(buildingCount, 8);
entries = struct('index', {}, 'sourceIndex', {}, 'sourceId', {}, 'name', {}, ...
    'buildingType', {}, 'z', {}, 'zSource', {}, 'centroid', {}, ...
    'radius', {}, 'bbox', {}, 'vertexCount', {}, 'lonlat', {}, 'xy', {});
%%
for i = 1:buildingCount
    ring = ringList{i};
    lon = ring(:, 1);
    lat = ring(:, 2);
    xy = [(lon - lon0) .* 111320 .* cosd(lat0), (lat - lat0) .* 110540];

    x = xy(:, 1);
    y = xy(:, 2);
    xClosed = [x; x(1)];
    yClosed = [y; y(1)];
    crossTerm = xClosed(1:end-1) .* yClosed(2:end) - xClosed(2:end) .* yClosed(1:end-1);
    area2 = sum(crossTerm);

    if abs(area2) < eps
        centroid = mean(xy, 1);
    else
        cx = sum((xClosed(1:end-1) + xClosed(2:end)) .* crossTerm) / (3 * area2);
        cy = sum((yClosed(1:end-1) + yClosed(2:end)) .* crossTerm) / (3 * area2);
        centroid = [cx cy];
    end

    radius = max(sqrt(sum((xy - centroid).^2, 2))) + opts.ThreatRadiusMargin;
    bbox = [min(xy(:, 1)) min(xy(:, 2)) max(xy(:, 1)) max(xy(:, 2))];

    zc = NaN;
    zSource = 'default';

    heightMatch = regexp(heightTextList{i}, '[-+]?\d+(\.\d+)?', 'match', 'once');
    if ~isempty(heightMatch)
        heightValue = str2double(heightMatch);
        if isfinite(heightValue) && heightValue > 0
            zc = heightValue;
            zSource = 'height';
        end
    end

    if ~isfinite(zc)
        levelMatch = regexp(levelsTextList{i}, '[-+]?\d+(\.\d+)?', 'match', 'once');
        if ~isempty(levelMatch)
            levelValue = str2double(levelMatch);
            if isfinite(levelValue) && levelValue > 0
                zc = levelValue * opts.FloorHeight;
                zSource = 'levels';
            end
        end
    end

    if ~isfinite(zc)
        typeKey = lower(strtrim(char(string(buildingTypeList{i}))));
        typeKey = regexprep(typeKey, '[^a-z0-9]+', '_');
        typeKey = regexprep(typeKey, '^_+|_+$', '');
        if isempty(typeKey)
            typeKey = 'unknown';
        end

        heightTypeNames = fieldnames(heightByType);
        heightTypeIdx = find(strcmp(heightTypeNames, typeKey), 1);
        if ~isempty(heightTypeIdx)
            zc = heightByType.(heightTypeNames{heightTypeIdx});
        else
            zc = opts.DefaultHeight;
        end
        zSource = 'default';
    end

    if strcmp(zSource, 'height')
        stats.withHeight = stats.withHeight + 1;
    elseif strcmp(zSource, 'levels')
        stats.withLevels = stats.withLevels + 1;
    else
        stats.withDefaultHeight = stats.withDefaultHeight + 1;
    end

    stats.threatsCreated = stats.threatsCreated + 1;
    threatRows(i, :) = [centroid(1) centroid(2) zc radius bbox];

    entry = struct();
    entry.index = i;
    entry.sourceIndex = sourceIndexList(i);
    entry.sourceId = sourceIdList{i};
    entry.name = nameList{i};
    entry.buildingType = buildingTypeList{i};
    entry.z = zc;
    entry.zSource = zSource;
    entry.centroid = centroid;
    entry.radius = radius;
    entry.bbox = bbox;
    entry.vertexCount = size(xy, 1);
    entry.lonlat = ring;
    entry.xy = xy;
    entries(end + 1, 1) = entry; %#ok<AGROW>
end
%%
threats = threatRows(1:stats.threatsCreated, :);

meta = struct();
meta.sourceFile = filePath;
meta.format = 'geojson';
meta.origin = struct('lon0', lon0, 'lat0', lat0, 'mode', 'min');
meta.bounds = struct('minLon', minLon, 'maxLon', maxLon, 'minLat', minLat, 'maxLat', maxLat);
meta.options = opts;
meta.stats = stats;
meta.entries = entries;

if opts.Verbose
    fprintf('\n===== GEOJSON BUILDING THREAT LOADER =====\n');
    fprintf('source file              : %s\n', meta.sourceFile);
    fprintf('building objects read    : %d\n', stats.buildingObjectsRead);
    fprintf('building polygons read   : %d\n', stats.buildingPolygonsRead);
    fprintf('threat rows created      : %d\n', stats.threatsCreated);
    fprintf('z source height          : %d\n', stats.withHeight);
    fprintf('z source levels          : %d\n', stats.withLevels);
    fprintf('z source default         : %d\n', stats.withDefaultHeight);
    fprintf('skipped no building tag  : %d\n', stats.skippedNoBuildingTag);
    fprintf('skipped invalid polygons : %d\n', stats.skippedInvalidPolygon);
    fprintf('output threat format     : [xc yc zc R x_min y_min x_max y_max]\n');
    fprintf('==========================================\n\n');
end

end
