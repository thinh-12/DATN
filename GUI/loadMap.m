function loadMap(ax, lbl)

    projectRoot = fileparts(fileparts(mfilename('fullpath')));
    addpath(genpath(projectRoot));

    spsoDir = fullfile(projectRoot, 'SPSO');
    files = dir(fullfile(spsoDir, '*.geojson'));

    %if isempty(files)
        %error('loadMap:OverpassFileNotFound', ...
            %'Khong tim thay file GeoJSON .geojson trong folder: %s', spsoDir);
    %end

    [~, idx] = max([files.bytes]);
    overpassFile = fullfile(files(idx).folder, files(idx).name);
    fprintf('Tải map: sử dụng Overpass file: %s\n', overpassFile);

    opts = struct();
    opts.ThreatRadiusMargin = 10;
    opts.FloorHeight = 3.3;
    opts.DefaultHeight = 20;
    opts.MapPadding = 50;
    opts.ZMax = 50;
    opts.Verbose = true;

    model = CreateModel_Overpass(overpassFile, opts);
    model.zmin = 10;
    model.dijkstra_min_rel_z = 10;

    H = model.H;
    threats = model.threats;

    collision_margin = model.collision_margin;
    danger_margin = model.danger_margin;

    cla(ax);
    hold(ax, 'on');
%%
    hGround = surf(ax, ...
        [1 model.MAPSIZE_X; 1 model.MAPSIZE_X], ...
        [1 1; model.MAPSIZE_Y model.MAPSIZE_Y], ...
        [0 0; 0 0], ...
        'EdgeColor', [0.80 0.85 0.80], ...
        'FaceColor', [0 0 0], ... %0.90 0.94 0.90
        'FaceAlpha', 0.65);

    hGround.PickableParts = 'all';
    hGround.HitTest = 'on';
    hGround.ButtonDownFcn = @(~, event) mapClick(ax, lbl, event);
%%
    hNoFlyZones = gobjects(0, 1);
    for k = 1:size(threats, 1)
        cx = threats(k, 1);
        cy = threats(k, 2);
        zThreat = threats(k, 3);
        rThreat = threats(k, 4) + collision_margin;
        zTop = zThreat + danger_margin;

        if any(~isfinite([cx cy zThreat rThreat]))
            continue;
        end

        radius = max(0, rThreat);

        if radius <= 0
            continue;
        end

        [xc, yc, zc] = cylinder(radius, 12);
        xc = xc + cx;
        yc = yc + cy;
        zc = zc * max(1, zTop); %%

        hCylinder = mesh(ax, xc, yc, zc);
        set(hCylinder, ...
            'edgecolor', 'none', ...
            'facecolor', '#FF0000', ...
            'FaceAlpha', .06, ...
            'HitTest', 'off', ...
            'PickableParts', 'none');
        hNoFlyZones(end + 1, 1) = hCylinder; %#ok<AGROW>
    end
%%
    hBuildings = gobjects(0, 1);

    entries = model.overpass_meta.entries;
    for i = 1:numel(entries)
        xy = entries(i).xy;
        zTop = entries(i).z;

        if size(xy, 1) < 3 || ~isfinite(zTop) || zTop <= 0
            continue;
        end

        n = size(xy, 1);
        hTop = patch(ax, ...
            'XData', xy(:, 1), ...
            'YData', xy(:, 2), ...
            'ZData', zTop * ones(n, 1), ...
            'FaceColor', [0.62 0.65 0.70], ...
            'EdgeColor', [0.20 0.20 0.20], ...
            'FaceAlpha', 0.85, ...
            'LineWidth', 0.45, ...
            'HitTest', 'off', ...
            'PickableParts', 'none');
        hBuildings(end + 1, 1) = hTop; %#ok<AGROW>

        for k = 1:n
            k2 = k + 1;
            if k2 > n
                k2 = 1;
            end

            hSide = patch(ax, ...
                'XData', [xy(k, 1) xy(k2, 1) xy(k2, 1) xy(k, 1)], ...
                'YData', [xy(k, 2) xy(k2, 2) xy(k2, 2) xy(k, 2)], ...
                'ZData', [0 0 zTop zTop], ...
                'FaceColor', [0.46 0.50 0.56], ...
                'EdgeColor', [0.25 0.25 0.25], ...
                'FaceAlpha', 0.45, ...
                'LineWidth', 0.35, ...
                'HitTest', 'off', ...
                'PickableParts', 'none');
            hBuildings(end + 1, 1) = hSide; %#ok<AGROW>
        end
    end

    colormap(ax, parula);
    view(ax, 45, 32);
    grid(ax, 'on');
    axis(ax, 'vis3d');
    pbaspect(ax, [1 1 0.45]);
    title(ax, 'Môi trường làm việc và vị trí Drone');
    xlabel(ax, 'x [m]');
    ylabel(ax, 'y [m]');
    zlabel(ax, 'z [m]');

    maxThreatZ = max(threats(:, 3) + danger_margin);

    xlim(ax, [1 size(H, 2)]);
    ylim(ax, [1 size(H, 1)]);
    zlim(ax, [0 max(100, maxThreatZ + 50)]);

    ax.UserData.mode = '';
    ax.UserData.map = model;
    ax.UserData.H = H;
    ax.UserData.threats = threats;
    ax.UserData.collision_margin = collision_margin;
    ax.UserData.danger_margin = danger_margin;
    ax.UserData.environment_source = 'overpass';

    ax.UserData.uav = [];
    ax.UserData.start = [];
    ax.UserData.end = [];

    ax.UserData.hUAV = [];
    ax.UserData.hStart = [];
    ax.UserData.hEnd = [];
    ax.UserData.hPath = [];
    ax.UserData.hAnim = [];
    ax.UserData.hNoFlyZones = hNoFlyZones;
    ax.UserData.hBuildings = hBuildings;
    ax.UserData.isRunning = false;

    stats = model.overpass_meta.stats;
    %lbl.Text = sprintf('Trạng thái: Đã tải Overpass. mối đe dọa = %d, ' ,... 
        %model.nThreats, stats.withDefaultHeight);

    drones = GetDroneFleet(H);
    drones = drones(1, :);

    for i = 1:size(drones, 1)
        xi = max(1, min(size(H, 2), round(drones(i, 1))));
        yi = max(1, min(size(H, 1), round(drones(i, 2))));
        zDrone = drones(i, 3) + H(yi, xi);

        markerColor = [0 0.65 0];
        markerSize = 6;

        hDrone = plot3(ax, drones(i, 1), drones(i, 2), zDrone, ...
            'o', ...
            'Color', markerColor, ...
            'MarkerFaceColor', markerColor, ...
            'MarkerSize', markerSize, ...
            'LineWidth', 1.5);
        hDrone.HitTest = 'off';
        hDrone.PickableParts = 'none';

        text(ax, drones(i, 1), drones(i, 2), zDrone + 18, ...
            sprintf('Drone %d', i), ...
            'Color', markerColor, ...
            'FontWeight', 'bold', ...
            'FontSize', 9, ...
            'BackgroundColor', [1 1 1], ...
            'Margin', 1, ...
            'HorizontalAlignment', 'center', ...
            'HitTest', 'off', ...
            'PickableParts', 'none');
    end
end
