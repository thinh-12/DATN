function [info, model, spso] = TEST_EvaluateBestPath(runSPSO)
% TEST_EvaluateBestPath
% Flow goi ham da chuan hoa san:
%   CreateModel_Overpass -> EvaluateThreatSimple -> SPSO_RUN -> plot.

clc;

if nargin < 1 || isempty(runSPSO)
    runSPSO = true;
end

baseDir = fileparts(mfilename('fullpath'));
addpath(baseDir);

%% 1) CREATE MODEL: lay thong so tu CreateModel_Overpass
geojsonFiles = dir(fullfile(baseDir, '*.geojson'));
if isempty(geojsonFiles)
    error('TEST_EvaluateBestPath:NoGeoJSON', ...
        'Khong tim thay file .geojson trong folder: %s', baseDir);
end

[~, idx] = max([geojsonFiles.bytes]);
overpassFile = fullfile(geojsonFiles(idx).folder, geojsonFiles(idx).name);
model = CreateModel_Overpass(overpassFile);

% Chi gan diem bay cho bai test. Cac thong so con lai giu trong model.
model.start = [900; 1100; 10];
model.end = [950; 900; 10];
model.original_start = model.start;
model.original_end = model.end;

%% 2) EVALUATE: lay moi truong/node va duong Dijkstra ban dau
info = EvaluateThreatSimple(model);

model.dijkstra_info = info;
model.dijkstra_path_xyz = info.selected_nodes_xyz;
model.dijkstra_path_xy = info.selected_nodes_xyz(:, 1:2);

%% 3) SPSO: truyen dung model va info qua SPSO_RUN
if runSPSO
    [~, ~, spso, model] = SPSO_RUN(model, info);
else
    spso = struct();
    spso.skipped = true;
    spso.best_path_xyz = info.selected_nodes_xyz;
    model.spso = spso;
    model.spso_path_xyz = info.selected_nodes_xyz;
end

%% 4) VE HINH CHUNG MOI TRUONG + NODE + DIJKSTRA + SPSO THEO STYLE MAU
plotThreatModelFigures(model, info);


end

% =========================================================================
function abPath = getABPathForPlot(model, info, fallbackPath)

if isfield(info, 'start_abs') && isfield(info, 'end_abs') && ...
        ~isempty(info.start_abs) && ~isempty(info.end_abs)
    abPath = [info.start_abs(:)'; info.end_abs(:)'];
elseif isfield(model, 'original_start') && isfield(model, 'original_end') && ...
        numel(model.original_start) >= 3 && numel(model.original_end) >= 3
    abPath = [model.original_start(:)'; model.original_end(:)'];
elseif ~isempty(fallbackPath) && size(fallbackPath, 2) >= 3
    abPath = [fallbackPath(1, 1:3); fallbackPath(end, 1:3)];
else
    abPath = zeros(0, 3);
end

end

% =========================================================================
function plotDijkstraPath2D(ax, dijkstraPath)

path = dijkstraPath;

if isempty(path)
    return;
end

hold(ax, 'on');

plot(ax, path(:, 1), path(:, 2), '-', ...
    'Color', [0.00 0.00 0.00], ...
    'LineWidth', 7.0, ...
    'HandleVisibility', 'off');

plot(ax, path(:, 1), path(:, 2), '-', ...
    'Color', [1.00 0.00 1.00], ...
    'LineWidth', 3.2, ...
    'DisplayName', 'Duong Dijkstra');

plot(ax, path(:, 1), path(:, 2), 'o', ...
    'Color', [1.00 0.00 1.00], ...
    'MarkerFaceColor', [1.00 1.00 0.00], ...
    'MarkerSize', 7, ...
    'LineWidth', 1.2, ...
    'HandleVisibility', 'off');

end

% =========================================================================
function plotDijkstraPath3D(ax, dijkstraPath)

path = dijkstraPath;

if isempty(path)
    return;
end

if size(path, 2) ~= 3
    warning('TEST_EvaluateBestPath:DijkstraPathNot3D', ...
        'Duong bay Dijkstra khong phai Nx3 nen khong plot tren axes 3D.');
    return;
end

hold(ax, 'on');

plot3(ax, path(:, 1), path(:, 2), path(:, 3), '-', ...
    'Color', [0.00 0.00 0.00], ...
    'LineWidth', 8.0, ...
    'HandleVisibility', 'off');

plot3(ax, path(:, 1), path(:, 2), path(:, 3), '-', ...
    'Color', [1.00 0.00 1.00], ...
    'LineWidth', 3.5, ...
    'DisplayName', 'Duong Dijkstra');

plot3(ax, path(:, 1), path(:, 2), path(:, 3), 'o', ...
    'Color', [1.00 0.00 1.00], ...
    'MarkerFaceColor', [1.00 1.00 0.00], ...
    'MarkerSize', 7, ...
    'LineWidth', 1.2, ...
    'HandleVisibility', 'off');

end

% =========================================================================
function plotSPSOPath2D(ax, spsoPath)

path = spsoPath;

if isempty(path)
    return;
end

hold(ax, 'on');

plot(ax, path(:, 1), path(:, 2), '-', ...
    'Color', [0.00 0.20 0.00], ...
    'LineWidth', 7.0, ...
    'HandleVisibility', 'off');

plot(ax, path(:, 1), path(:, 2), '-', ...
    'Color', [0.00 1.00 0.00], ...
    'LineWidth', 3.2, ...
    'DisplayName', 'Duong SPSO');

plot(ax, path(:, 1), path(:, 2), 's', ...
    'Color', [0.00 0.45 0.00], ...
    'MarkerFaceColor', [0.00 1.00 0.00], ...
    'MarkerSize', 6, ...
    'LineWidth', 1.1, ...
    'HandleVisibility', 'off');

end

% =========================================================================
function plotSPSOPath3D(ax, spsoPath)

path = spsoPath;

if isempty(path)
    return;
end

if size(path, 2) ~= 3
    return;
end

hold(ax, 'on');

plot3(ax, path(:, 1), path(:, 2), path(:, 3), '-', ...
    'Color', [0.00 0.20 0.00], ...
    'LineWidth', 8.0, ...
    'HandleVisibility', 'off');

plot3(ax, path(:, 1), path(:, 2), path(:, 3), '-', ...
    'Color', [0.00 1.00 0.00], ...
    'LineWidth', 3.5, ...
    'DisplayName', 'Duong SPSO');

plot3(ax, path(:, 1), path(:, 2), path(:, 3), 's', ...
    'Color', [0.00 0.45 0.00], ...
    'MarkerFaceColor', [0.00 1.00 0.00], ...
    'MarkerSize', 6, ...
    'LineWidth', 1.1, ...
    'HandleVisibility', 'off');

end

% =========================================================================
function plotThreatModelFigures(model, info)

H = model.H;
dijkstraPath = info.selected_nodes_xyz;
spsoPath = [];

if isfield(model, 'spso_path_xyz') && ~isempty(model.spso_path_xyz)
    spsoPath = model.spso_path_xyz;
end

pathXYZ = getABPathForPlot(model, info, dijkstraPath);

fitPath2D = pathXYZ;
if ~isempty(dijkstraPath)
    fitPath2D = [fitPath2D(:, 1:2); dijkstraPath(:, 1:2)];
end
if ~isempty(spsoPath)
    fitPath2D = [fitPath2D(:, 1:2); spsoPath(:, 1:2)];
end

fitPath3D = pathXYZ;
if ~isempty(dijkstraPath) && size(dijkstraPath, 2) == 3
    fitPath3D = [fitPath3D; dijkstraPath(:, 1:3)];
end
if ~isempty(spsoPath) && size(spsoPath, 2) == 3
    fitPath3D = [fitPath3D; spsoPath(:, 1:3)];
end

fig1 = figure('Name', '2D - Moi de doa va duong bay', ...
    'Units', 'normalized', ...
    'OuterPosition', [0.02 0.08 0.46 0.84]);
ax1 = axes('Parent', fig1);
plot2DBase(ax1, H);
title(ax1, 'Moi truong Dijkstra trong mat phang XY');
draw2DBuildingFootprints(ax1, model);
draw2DThreatCircles(ax1, info, model);
draw2DPrismFootprints(ax1, info, false);
draw2DAB(ax1, pathXYZ);
plotDijkstraPath2D(ax1, dijkstraPath);
plotSPSOPath2D(ax1, spsoPath);
draw2DSelectedDistanceLines(ax1, info, model);
fit2DAxes(ax1, H, fitPath2D, info, 90);
legend(ax1, 'show', 'Location', 'bestoutside');

fig2 = figure('Name', '2D - Nut ung vien quanh moi de doa', ...
    'Units', 'normalized', ...
    'OuterPosition', [0.50 0.08 0.46 0.84]);
ax2 = axes('Parent', fig2);
plot2DBase(ax2, H);
title(ax2, 'Nut ung vien va duong bay trong mat phang XY');
draw2DBuildingFootprints(ax2, model);
draw2DThreatCircles(ax2, info, model);
draw2DPrismFootprints(ax2, info, true);
draw2DAB(ax2, pathXYZ);
plotDijkstraPath2D(ax2, dijkstraPath);
plotSPSOPath2D(ax2, spsoPath);
draw2DSelectedDistanceLines(ax2, info, model);
fit2DAxes(ax2, H, fitPath2D, info, 90);
legend(ax2, 'show', 'Location', 'bestoutside');

fig3 = figure('Name', '3D - Lang tru va nut ung vien', ...
    'Units', 'normalized', ...
    'OuterPosition', [0.02 0.05 0.46 0.86]);
ax3 = axes('Parent', fig3);
plot3DBase(ax3, model);
title(ax3, 'Moi truong Dijkstra trong khong gian XYZ');
drawOverpassThreatZones3D(ax3, model);
drawOverpassBuildings3D(ax3, model);
draw3DPrisms(ax3, info, true, model);
plotDijkstraPath3D(ax3, dijkstraPath);
plotSPSOPath3D(ax3, spsoPath);
fit3DAxes(ax3, H, fitPath3D, info, 120, model);
view(ax3, 3);
legend(ax3, 'show', 'Location', 'bestoutside');

fig4 = figure('Name', '3D - Moi truong va duong bay', ...
    'Units', 'normalized', ...
    'OuterPosition', [0.50 0.05 0.46 0.86]);
ax4 = axes('Parent', fig4);
plot3DBase(ax4, model);
title(ax4, 'Moi truong, Dijkstra va SPSO trong khong gian XYZ');
drawOverpassThreatZones3D(ax4, model);
drawOverpassBuildings3D(ax4, model);
draw3DPrisms(ax4, info, true, model);
draw3DAB(ax4, pathXYZ);
plotDijkstraPath3D(ax4, dijkstraPath);
plotSPSOPath3D(ax4, spsoPath);
fit3DAxes(ax4, H, fitPath3D, info, 120, model);
view(ax4, 3);
legend(ax4, 'show', 'Location', 'bestoutside');

end

% =========================================================================
function plot2DBase(ax, H)

imagesc(ax, H);
axis(ax, 'image');
set(ax, 'YDir', 'normal');
hold(ax, 'on');
grid(ax, 'on');
box(ax, 'on');
colormap(ax, parula);
hMin = min(H(:));
hMax = max(H(:));
if hMin == hMax
    hMax = hMin + 1;
end
clim(ax, [hMin hMax]);
colorbar(ax);
xlabel(ax, 'Truc X');
ylabel(ax, 'Truc Y');
ax.Color = [0.12 0.09 0.42];
ax.GridColor = [0.05 0.05 0.18];
ax.GridAlpha = 0.28;

end

% =========================================================================
function plot3DBase(ax, model)

H = model.H;
[ny, nx] = size(H);

surf(ax, [1 nx; 1 nx], [1 1; ny ny], [0 0; 0 0], ...
    'EdgeColor', [0.80 0.85 0.80], ...
    'FaceColor', [0 0 0], ...
    'FaceAlpha', 0.65, ...
    'LineWidth', 0.35, ...
    'HandleVisibility', 'off');

hold(ax, 'on');
grid(ax, 'on');
box(ax, 'on');
colormap(ax, parula);
view(ax, 45, 32);
xlim(ax, [1 nx]);
ylim(ax, [1 ny]);
zlim(ax, [0 max(100, max(H(:)) + 100)]);
xlabel(ax, 'Truc X');
ylabel(ax, 'Truc Y');
zlabel(ax, 'Truc Z');
axis(ax, 'vis3d');
pbaspect(ax, [1 1 0.45]);

axes(ax);
material dull;
camlight left;
lighting gouraud;

end

% =========================================================================
function draw2DBuildingFootprints(ax, model)

if ~isfield(model, 'overpass_meta') || ~isfield(model.overpass_meta, 'entries') || isempty(model.overpass_meta.entries)
    return;
end

entries = model.overpass_meta.entries;
for i = 1:numel(entries)
    if ~isfield(entries(i), 'xy') || isempty(entries(i).xy)
        continue;
    end

    xy = entries(i).xy;
    if size(xy, 1) < 3
        continue;
    end

    if i == 1
        patch(ax, 'XData', xy(:, 1), 'YData', xy(:, 2), ...
            'FaceColor', [0.62 0.65 0.70], ...
            'EdgeColor', [0.20 0.20 0.20], ...
            'FaceAlpha', 0.32, ...
            'LineWidth', 0.45, ...
            'HandleVisibility', 'off');
    else
        patch(ax, 'XData', xy(:, 1), 'YData', xy(:, 2), ...
            'FaceColor', [0.62 0.65 0.70], ...
            'EdgeColor', [0.20 0.20 0.20], ...
            'FaceAlpha', 0.32, ...
            'LineWidth', 0.45, ...
            'HandleVisibility', 'off');
    end
end

end
% =========================================================================
function draw2DThreatCircles(ax, info, model)

if nargin < 3 || ~isfield(model, 'threats') || isempty(model.threats)
    allThreats = zeros(0, 4);
else
    allThreats = model.threats(:, 1:min(size(model.threats, 2), 4));
end

selectedThreats = zeros(0, 6);
if isfield(info, 'selected_threats') && ~isempty(info.selected_threats)
    selectedThreats = info.selected_threats;
elseif isfield(info, 'threats_on_way') && ~isempty(info.threats_on_way)
    selectedThreats = info.threats_on_way;
end

if isempty(allThreats) && isempty(selectedThreats)
    return;
end

theta = linspace(0, 2*pi, 160);

for ii = 1:size(allThreats, 1)
    xc = allThreats(ii, 1);
    yc = allThreats(ii, 2);
    rr = allThreats(ii, 4);
    xx = xc + rr * cos(theta);
    yy = yc + rr * sin(theta);
    plot(ax, xx, yy, '-', 'Color', [0.55 0.55 0.55], ...
        'LineWidth', 0.7, 'HandleVisibility', 'off');
end

for ii = 1:size(selectedThreats, 1)
    xc = selectedThreats(ii, 1);
    yc = selectedThreats(ii, 2);
    rr = selectedThreats(ii, 4);
    xx = xc + rr * cos(theta);
    yy = yc + rr * sin(theta);

    if ii == 1
        plot(ax, xx, yy, '-', 'Color', [1.00 0.08 0.05], ...
            'LineWidth', 1.7, 'DisplayName', 'Moi de doa trong vung quet');
        plot(ax, xc, yc, 'x', 'Color', [1.00 0.00 0.00], ...
            'MarkerSize', 8, 'LineWidth', 1.8, 'HandleVisibility', 'off');
    else
        plot(ax, xx, yy, '-', 'Color', [1.00 0.08 0.05], ...
            'LineWidth', 1.7, 'HandleVisibility', 'off');
        plot(ax, xc, yc, 'x', 'Color', [1.00 0.00 0.00], ...
            'MarkerSize', 8, 'LineWidth', 1.8, 'HandleVisibility', 'off');
    end

    text(ax, xc + 5, yc + 5, sprintf('T%d', ii), ...
        'Color', [1.00 0.00 0.00], ...
        'FontSize', 8, ...
        'FontWeight', 'bold', ...
        'BackgroundColor', [1.00 1.00 0.78], ...
        'Margin', 1, ...
        'Clipping', 'on');
end

end

% =========================================================================
function draw2DSelectedDistanceLines(ax, info, model)

selectedThreats = zeros(0, 6);
if isfield(info, 'selected_threats') && ~isempty(info.selected_threats)
    selectedThreats = info.selected_threats;
elseif isfield(info, 'threats_on_way') && ~isempty(info.threats_on_way)
    selectedThreats = info.threats_on_way;
end

if isempty(selectedThreats)
    return;
end

abPath = getABPathForPlot(model, info, []);
if isempty(abPath) || size(abPath, 2) < 2
    return;
end

A = abPath(1, 1:2);
B = abPath(end, 1:2);
AB = B - A;
denom = dot(AB, AB);
if denom <= eps
    return;
end

shown = false;
for ii = 1:size(selectedThreats, 1)
    if size(selectedThreats, 2) < 4 || any(~isfinite(selectedThreats(ii, 1:4)))
        continue;
    end

    center = selectedThreats(ii, 1:2);
    if size(selectedThreats, 2) >= 5 && isfinite(selectedThreats(ii, 5))
        tau = min(max(selectedThreats(ii, 5), 0), 1);
    else
        tau = dot(center - A, AB) / denom;
        tau = min(max(tau, 0), 1);
    end

    foot = A + tau * AB;
    distValue = norm(center - foot);
    if size(selectedThreats, 2) >= 6 && isfinite(selectedThreats(ii, 6))
        distValue = selectedThreats(ii, 6);
    end

    if ~shown
        plot(ax, [center(1) foot(1)], [center(2) foot(2)], '-', ...
            'Color', [0.00 1.00 1.00], ...
            'LineWidth', 2.0, ...
            'DisplayName', 'Khoang cach den AB');
        shown = true;
    else
        plot(ax, [center(1) foot(1)], [center(2) foot(2)], '-', ...
            'Color', [0.00 1.00 1.00], ...
            'LineWidth', 2.0, ...
            'HandleVisibility', 'off');
    end

    plot(ax, foot(1), foot(2), 'o', ...
        'MarkerSize', 5, ...
        'MarkerFaceColor', [0.00 1.00 1.00], ...
        'MarkerEdgeColor', [0.00 0.00 0.00], ...
        'HandleVisibility', 'off');

    mid = (center + foot) / 2;
    text(ax, mid(1), mid(2), sprintf('d=%.1f', distValue), ...
        'Color', [0.00 0.20 0.35], ...
        'FontSize', 8, ...
        'FontWeight', 'bold', ...
        'BackgroundColor', [0.80 1.00 1.00], ...
        'Margin', 1, ...
        'Clipping', 'on', ...
        'HandleVisibility', 'off');
end

end
% =========================================================================
function draw2DPrismFootprints(ax, info, showNodes)

if ~isfield(info, 'prisms') || isempty(info.prisms)
    return;
end

for pk = 1:numel(info.prisms)
    pr = info.prisms{pk};

    if ~isfield(pr, 'baseXY') || isempty(pr.baseXY)
        continue;
    end

    base = pr.baseXY;
    baseClosed = [base; base(1, :)];
    plot(ax, baseClosed(:, 1), baseClosed(:, 2), '-', ...
        'Color', [1.00 0.95 0.00], ...
        'LineWidth', 2.2, ...
        'HandleVisibility', 'off');

    if showNodes
        if pk == 1
            scatter(ax, base(:, 1), base(:, 2), 34, ...
                'MarkerFaceColor', [0.00 0.92 1.00], ...
                'MarkerEdgeColor', [0.00 0.00 0.00], ...
                'LineWidth', 1.1, ...
                'DisplayName', 'Nut bien');
        else
            scatter(ax, base(:, 1), base(:, 2), 34, ...
                'MarkerFaceColor', [0.00 0.92 1.00], ...
                'MarkerEdgeColor', [0.00 0.00 0.00], ...
                'LineWidth', 1.1, ...
                'HandleVisibility', 'off');
        end
    end
end

end

% =========================================================================
function draw2DAB(ax, pathXYZ)

if isempty(pathXYZ)
    return;
end

plot(ax, pathXYZ(:, 1), pathXYZ(:, 2), '-', ...
    'Color', [0.00 0.00 0.00], ...
    'LineWidth', 7.0, ...
    'HandleVisibility', 'off');

plot(ax, pathXYZ(:, 1), pathXYZ(:, 2), '-', ...
    'Color', [0.00 1.00 0.05], ...
    'LineWidth', 4.2, ...
    'DisplayName', 'Duong AB');

plot(ax, pathXYZ(1, 1), pathXYZ(1, 2), 'o', ...
    'MarkerSize', 12, ...
    'MarkerFaceColor', [0.00 1.00 0.05], ...
    'MarkerEdgeColor', [0 0 0], ...
    'LineWidth', 1.5, ...
    'DisplayName', 'Diem dau');

plot(ax, pathXYZ(end, 1), pathXYZ(end, 2), 'o', ...
    'MarkerSize', 12, ...
    'MarkerFaceColor', [1.00 0.00 0.00], ...
    'MarkerEdgeColor', [0 0 0], ...
    'LineWidth', 1.5, ...
    'DisplayName', 'Diem cuoi');

end

% =========================================================================
function draw3DPrisms(ax, info, showNodes, model)

if ~isfield(info, 'prisms') || isempty(info.prisms)
    return;
end

faceColor = [1.00 0.90 0.00];
edgeColor = [1.00 0.95 0.00];

for pk = 1:numel(info.prisms)
    pr = info.prisms{pk};

    if ~isfield(pr, 'base3') || isempty(pr.base3) || ~isfield(pr, 'top3') || isempty(pr.top3)
        continue;
    end

    base3 = pr.base3;
    top3 = pr.top3;
    baseDraw3 = base3;
    if nargin >= 4 && isfield(model, 'H') && ~isempty(model.H)
        baseDraw3(:, 3) = sampleGroundForPlot(baseDraw3(:, 1:2), model.H);
    end
    nn = size(base3, 1);

    patch(ax, 'XData', baseDraw3(:, 1), 'YData', baseDraw3(:, 2), 'ZData', baseDraw3(:, 3), ...
        'FaceColor', faceColor, 'FaceAlpha', 0.08, ...
        'EdgeColor', 'none', 'HandleVisibility', 'off');

    patch(ax, 'XData', top3(:, 1), 'YData', top3(:, 2), 'ZData', top3(:, 3), ...
        'FaceColor', faceColor, 'FaceAlpha', 0.12, ...
        'EdgeColor', 'none', 'HandleVisibility', 'off');

    for ii = 1:nn
        jj = ii + 1;
        if jj > nn
            jj = 1;
        end

        Xface = [baseDraw3(ii, 1) baseDraw3(jj, 1) top3(jj, 1) top3(ii, 1)];
        Yface = [baseDraw3(ii, 2) baseDraw3(jj, 2) top3(jj, 2) top3(ii, 2)];
        Zface = [baseDraw3(ii, 3) baseDraw3(jj, 3) top3(jj, 3) top3(ii, 3)];

        patch(ax, 'XData', Xface, 'YData', Yface, 'ZData', Zface, ...
            'FaceColor', faceColor, ...
            'FaceAlpha', 0.16, ...
            'EdgeColor', 'none', ...
            'HandleVisibility', 'off');
    end

    baseClosed = [baseDraw3; baseDraw3(1, :)];
    topClosed = [top3; top3(1, :)];

    if pk == 1
        plot3(ax, baseClosed(:, 1), baseClosed(:, 2), baseClosed(:, 3), '-', ...
            'Color', edgeColor, 'LineWidth', 1.8, 'DisplayName', 'Lang tru an toan');
    else
        plot3(ax, baseClosed(:, 1), baseClosed(:, 2), baseClosed(:, 3), '-', ...
            'Color', edgeColor, 'LineWidth', 1.8, 'HandleVisibility', 'off');
    end

    plot3(ax, topClosed(:, 1), topClosed(:, 2), topClosed(:, 3), '-', ...
        'Color', edgeColor, 'LineWidth', 1.8, 'HandleVisibility', 'off');

    for ii = 1:nn
        plot3(ax, [baseDraw3(ii, 1) top3(ii, 1)], ...
            [baseDraw3(ii, 2) top3(ii, 2)], ...
            [baseDraw3(ii, 3) top3(ii, 3)], '-', ...
            'Color', edgeColor, ...
            'LineWidth', 1.2, ...
            'HandleVisibility', 'off');
    end

    if showNodes && isfield(pr, 'nodes') && ~isempty(pr.nodes)
        nodes = pr.nodes;
        if pk == 1
            plot3(ax, nodes(:, 1), nodes(:, 2), nodes(:, 3), 'o', ...
                'MarkerSize', 4.6, ...
                'MarkerFaceColor', [0.00 0.92 1.00], ...
                'MarkerEdgeColor', [0.00 0.00 0.00], ...
                'LineWidth', 0.8, ...
                'DisplayName', 'Nut bay');
        else
            plot3(ax, nodes(:, 1), nodes(:, 2), nodes(:, 3), 'o', ...
                'MarkerSize', 4.6, ...
                'MarkerFaceColor', [0.00 0.92 1.00], ...
                'MarkerEdgeColor', [0.00 0.00 0.00], ...
                'LineWidth', 0.8, ...
                'HandleVisibility', 'off');
        end
    end

    if isfield(pr, 'C') && ~isempty(pr.C)
        zText = max(top3(:, 3)) + 5;
        text(ax, pr.C(1), pr.C(2), zText, sprintf('T%d', pk), ...
            'Color', [1.00 0.00 0.00], ...
            'FontSize', 8, ...
            'FontWeight', 'bold', ...
            'BackgroundColor', [1.00 1.00 0.78], ...
            'Margin', 1, ...
            'Clipping', 'on');
    end
end

end

% =========================================================================
function drawOverpassThreatZones3D(ax, model)

if ~isfield(model, 'threats') || isempty(model.threats)
    return;
end

threats = model.threats;
collisionMargin = 0;
if isfield(model, 'collision_margin') && ~isempty(model.collision_margin)
    collisionMargin = model.collision_margin;
end

dangerMargin = 0;
if isfield(model, 'danger_margin') && ~isempty(model.danger_margin)
    dangerMargin = model.danger_margin;
end

for k = 1:size(threats, 1)
    cx = threats(k, 1);
    cy = threats(k, 2);
    zThreat = max(0, threats(k, 3));
    radius = max(0, threats(k, 4) + collisionMargin);
    zTop = max(1, zThreat + dangerMargin);

    [xc, yc, zc] = cylinder(radius, 12);
    xc = xc + cx;
    yc = yc + cy;
    zc = zc * zTop;
    mesh(ax, xc, yc, zc, ...
        'edgecolor', 'none', ...
        'facecolor', '#FF0000', ...
        'FaceAlpha', 0.06, ...
        'HandleVisibility', 'off');
end

end

% =========================================================================
function drawOverpassBuildings3D(ax, model)

if ~isfield(model, 'overpass_meta') || ~isfield(model.overpass_meta, 'entries') || isempty(model.overpass_meta.entries)
    return;
end

entries = model.overpass_meta.entries;
for i = 1:numel(entries)
    if ~isfield(entries(i), 'xy') || isempty(entries(i).xy) || ~isfield(entries(i), 'z') || isempty(entries(i).z)
        continue;
    end

    xy = entries(i).xy;
    zTop = max(0, entries(i).z);
    n = size(xy, 1);
    if n < 3 || zTop <= 0
        continue;
    end
    patch(ax, 'XData', xy(:, 1), 'YData', xy(:, 2), 'ZData', zTop * ones(n, 1), ...
        'FaceColor', [0.62 0.65 0.70], ...
        'EdgeColor', [0.20 0.20 0.20], ...
        'FaceAlpha', 0.85, ...
        'LineWidth', 0.45, ...
        'HandleVisibility', 'off');

    for k = 1:n
        k2 = k + 1;
        if k2 > n
            k2 = 1;
        end

        patch(ax, ...
            'XData', [xy(k, 1) xy(k2, 1) xy(k2, 1) xy(k, 1)], ...
            'YData', [xy(k, 2) xy(k2, 2) xy(k2, 2) xy(k, 2)], ...
            'ZData', [0 0 zTop zTop], ...
            'FaceColor', [0.46 0.50 0.56], ...
            'EdgeColor', [0.25 0.25 0.25], ...
            'FaceAlpha', 0.45, ...
            'LineWidth', 0.35, ...
            'HandleVisibility', 'off');
    end
end

end
% =========================================================================
function z = sampleGroundForPlot(xy, H)

if isempty(xy)
    z = [];
    return;
end

x = min(max(round(xy(:, 1)), 1), size(H, 2));
y = min(max(round(xy(:, 2)), 1), size(H, 1));
z = H(sub2ind(size(H), y, x));
z = double(z(:));

end
% =========================================================================
function draw3DAB(ax, pathXYZ)

if isempty(pathXYZ)
    return;
end

plot3(ax, pathXYZ(:, 1), pathXYZ(:, 2), pathXYZ(:, 3), '-', ...
    'Color', [0.00 0.00 0.00], ...
    'LineWidth', 8.0, ...
    'HandleVisibility', 'off');

plot3(ax, pathXYZ(:, 1), pathXYZ(:, 2), pathXYZ(:, 3), '-', ...
    'Color', [0.00 1.00 0.05], ...
    'LineWidth', 4.6, ...
    'DisplayName', 'Duong AB');

plot3(ax, pathXYZ(1, 1), pathXYZ(1, 2), pathXYZ(1, 3), 'o', ...
    'MarkerSize', 12, ...
    'MarkerFaceColor', [0.00 1.00 0.05], ...
    'MarkerEdgeColor', [0 0 0], ...
    'LineWidth', 1.5, ...
    'DisplayName', 'Diem dau');

plot3(ax, pathXYZ(end, 1), pathXYZ(end, 2), pathXYZ(end, 3), 'o', ...
    'MarkerSize', 12, ...
    'MarkerFaceColor', [1.00 0.00 0.00], ...
    'MarkerEdgeColor', [0 0 0], ...
    'LineWidth', 1.5, ...
    'DisplayName', 'Diem cuoi');

end

% =========================================================================
function fit2DAxes(ax, H, pathXYZ, info, pad)

pts = collectXYForAxes(pathXYZ, info);

if isempty(pts)
    return;
end

xminPlot = max(1, min(pts(:, 1)) - pad);
xmaxPlot = min(size(H, 2), max(pts(:, 1)) + pad);
yminPlot = max(1, min(pts(:, 2)) - pad);
ymaxPlot = min(size(H, 1), max(pts(:, 2)) + pad);

if xminPlot < xmaxPlot && yminPlot < ymaxPlot
    xlim(ax, [xminPlot xmaxPlot]);
    ylim(ax, [yminPlot ymaxPlot]);
end

end

% =========================================================================
function fit3DAxes(ax, H, pathXYZ, info, pad, model)

if nargin < 6
    model = struct();
end

ptsZ = collectZForAxes(pathXYZ, info);

xlim(ax, [1 size(H, 2)]);
ylim(ax, [1 size(H, 1)]);

zMin = min(0, min(H(:)));
zMax = max(H(:)) + max(100, pad);

if ~isempty(ptsZ)
    zMax = max(zMax, max(ptsZ) + 40);
end

if isfield(model, 'threats') && ~isempty(model.threats)
    threatTop = model.threats(:, 3);
    if isfield(model, 'danger_margin') && ~isempty(model.danger_margin)
        threatTop = threatTop + model.danger_margin;
    end
    zMax = max(zMax, max(threatTop) + 25);
end

if isfield(model, 'overpass_meta') && isfield(model.overpass_meta, 'entries') && ~isempty(model.overpass_meta.entries)
    entries = model.overpass_meta.entries;
    for k = 1:numel(entries)
        if isfield(entries(k), 'z') && ~isempty(entries(k).z) && isfinite(entries(k).z)
            zMax = max(zMax, entries(k).z + 25);
        end
    end
end

children = findobj(ax, '-property', 'ZData');
for i = 1:numel(children)
    zData = get(children(i), 'ZData');
    if isnumeric(zData) && ~isempty(zData)
        zMax = max(zMax, max(zData(:)) + 20);
    end
end

if zMax <= zMin
    zMax = zMin + 1;
end

zlim(ax, [zMin zMax]);
axis(ax, 'vis3d');
pbaspect(ax, [1 1 0.45]);

end

% =========================================================================
function pts = collectXYForAxes(pathXYZ, info)

pts = zeros(0, 2);

if ~isempty(pathXYZ)
    pts = [pts; pathXYZ(:, 1:2)];
end

if isfield(info, 'threats_on_way') && ~isempty(info.threats_on_way)
    pts = [pts; info.threats_on_way(:, 1:2)];
end

if isfield(info, 'prisms') && ~isempty(info.prisms)
    for pk = 1:numel(info.prisms)
        pr = info.prisms{pk};
        if isfield(pr, 'baseXY') && ~isempty(pr.baseXY)
            pts = [pts; pr.baseXY]; %#ok<AGROW>
        end
    end
end

end

% =========================================================================
function z = collectZForAxes(pathXYZ, info)

z = zeros(0, 1);

if ~isempty(pathXYZ)
    z = [z; pathXYZ(:, 3)];
end

if isfield(info, 'prisms') && ~isempty(info.prisms)
    for pk = 1:numel(info.prisms)
        pr = info.prisms{pk};

        if isfield(pr, 'base3') && ~isempty(pr.base3)
            z = [z; pr.base3(:, 3)]; %#ok<AGROW>
        end

        if isfield(pr, 'top3') && ~isempty(pr.top3)
            z = [z; pr.top3(:, 3)]; %#ok<AGROW>
        end

        if isfield(pr, 'nodes') && ~isempty(pr.nodes)
            z = [z; pr.nodes(:, 3)]; %#ok<AGROW>
        end
    end
end

end






















