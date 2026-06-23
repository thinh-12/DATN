function runMain(ax,lbl)

    if ax.UserData.isRunning
        disp('Đang chạy thuật toán -> bỏ qua lệnh lặp');
        return;
    end

    ax.UserData.isRunning = true;
    cleanupObj = onCleanup(@() clearRunningFlag(ax));

    projectRoot = fileparts(fileparts(mfilename('fullpath')));
    addpath(genpath(projectRoot));

    model = ax.UserData.map;
    start = ax.UserData.start;
    drop  = ax.UserData.end;

    if isempty(model)
        lbl.Text = 'Lỗi: chưa tải bản đồ';
        return;
    end

    model.input_z_is_relative = true;
    model.zmin = 10;
    model.dijkstra_min_rel_z = 10;
    ax.UserData.map = model;

    if isempty(start)
        lbl.Text = 'Lỗi: chưa chọn điểm bắt đầu ';
        return;
    end

    if isempty(drop)
        lbl.Text = 'Lỗi: chưa chọn điểm đích';
        return;
    end

    lbl.Text = 'Trạng thái: đang chuẩn bị';
    drawnow;

    threats = model.threats;
    model.threats  = threats;
    model.nThreats = size(threats,1);

    collision_margin = model.collision_margin;
    danger_margin = model.danger_margin;
    ax.UserData.collision_margin = collision_margin;
    ax.UserData.danger_margin = danger_margin;
%%
    if isRelativePointInsideThreat(start, model.H, threats, collision_margin, danger_margin) %% check
        showRunWarning(ax, lbl, ...
            'Điểm bắt đầu nằm trong vùng va chạm, vui lòng chọn lại', ...
            'Cảnh báo');
        return;
    end

    if isRelativePointInsideThreat(drop, model.H, threats, collision_margin, danger_margin)
        showRunWarning(ax, lbl, ...
            'Điểm kết thúc nằm trong vùng va chạm, vui lòng chọn lại', ...
            'Cảnh báo');
        return;
    end
%%
    dronesAll = GetDroneFleet(model.H);
    bestIdx = 1;
    drones = dronesAll(bestIdx, :);
    uav = drones;

    disp('==== Lấy thông tin Drone====');
    fprintf('>>> Drone = %d\n', bestIdx);
    disp('Vị trí Drone cố định');
    disp(uav);

    model1 = model;
    model1.start = uav;
    model1.end   = start;

    model1.threats  = threats;
    model1.nThreats = size(threats,1);

    disp('--- Chạy DIJKSTRA + SPSO chặng 1 ---');
    disp(model1.start);
    disp(model1.end);
%%
    sol1 = PlanSingleLeg(model1);
%%
    if ~sol1.is_valid
        lbl.Text = 'Không tìm thấy được đường bay chặng 1';
        return;
    end

    model2 = model;
    model2.start = start;
    model2.end   = drop;

    model2.threats  = threats;
    model2.nThreats = size(threats,1);

    disp('--- Chạy DIJKSTRA + SPSO chặng 2 ---');
    disp(model2.start);
    disp(model2.end);

    sol2 = PlanSingleLeg(model2);

    if ~sol2.is_valid
        lbl.Text = 'Không tìm thấy được đường bay chặng 2';
        return;
    end

    path1 = double(sol1.path_xyz);
    path2 = double(sol2.path_xyz);

    if size(path1,1) < 2 || size(path2,1) < 2
        lbl.Text = 'Lỗi đường bay không hợp lệ';
        return;
    end

    if norm(path1(end,:) - path2(1,:)) > 1e-6
        path2(1,:) = path1(end,:);
    end

    path_full = [path1; path2(2:end,:)];

    x_full = path_full(:,1)';
    y_full = path_full(:,2)';
    z_full = path_full(:,3)';

    pickup_idx = size(path1,1);
    drop_idx   = size(path_full,1);

    cla(ax);
    hold(ax,'on');

    if logical(model.overpass_flat_ground)
        surf(ax, ...
            [1 model.MAPSIZE_X; 1 model.MAPSIZE_X], ...
            [1 1; model.MAPSIZE_Y model.MAPSIZE_Y], ...
            [0 0; 0 0], ...
            'EdgeColor', [0.80 0.85 0.80], ...
            'FaceColor', [0.90 0.94 0.90], ...
            'FaceAlpha', 0.65);
    else
        [X, Y] = meshgrid(1:size(model.H, 2), 1:size(model.H, 1));
        surf(ax, X, Y, model.H, 'EdgeColor', 'none');
    end

    for k = 1:size(threats,1)
        cx = threats(k,1);
        cy = threats(k,2);
        zThreat = threats(k,3);
        rThreat = threats(k,4) + collision_margin;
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
        zc = zc * max(1, zTop);

        hCylinder = mesh(ax, xc, yc, zc);
        set(hCylinder, ...
            'edgecolor', 'none', ...
            'facecolor', '#FF0000', ...
            'FaceAlpha', .06, ...
            'HitTest', 'off', ...
            'PickableParts', 'none');
    end

    entries = model.overpass_meta.entries;
    for i = 1:numel(entries)
        xy = entries(i).xy;
        zTop = entries(i).z;

        if size(xy, 1) < 3 || ~isfinite(zTop) || zTop <= 0
            continue;
        end

        n = size(xy, 1);
        patch(ax, ...
            'XData', xy(:, 1), ...
            'YData', xy(:, 2), ...
            'ZData', zTop * ones(n, 1), ...
            'FaceColor', [0.62 0.65 0.70], ...
            'EdgeColor', [0.20 0.20 0.20], ...
            'FaceAlpha', 0.85, ...
            'LineWidth', 0.45, ...
            'HitTest', 'off', ...
            'PickableParts', 'none');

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
                'HitTest', 'off', ...
                'PickableParts', 'none');
        end
    end

    colormap(ax, parula);
    view(ax,45,32);
    grid(ax,'on');
    axis(ax,'vis3d');
    pbaspect(ax, [1 1 0.45]);
    title(ax,'Môi trường lạm việc, vị trí và đường bay Drone');
    xlabel(ax,'x [m]'); % xem xét lại
    ylabel(ax,'y [m]');%
    zlabel(ax,'z [m]');%

    maxThreatZ = max(threats(:, 3) + danger_margin);
    xlim(ax, [1 size(model.H, 2)]);
    ylim(ax, [1 size(model.H, 1)]);
    zlim(ax, [0 max(100, maxThreatZ + 50)]);

    hPath = plot3(ax, x_full, y_full, z_full, ...
        'k.-', ...
        'LineWidth', 2.8, ...
        'MarkerSize', 12);
    hPath.HitTest = 'off';
    hPath.PickableParts = 'none';
    ax.UserData.hPath = hPath;

    plot3(ax, x_full(1), y_full(1), z_full(1), 'go', 'MarkerSize',10, 'MarkerFaceColor','g');
    plot3(ax, x_full(pickup_idx), y_full(pickup_idx), z_full(pickup_idx), 'ro', 'MarkerSize',10, 'MarkerFaceColor','r');
    plot3(ax, x_full(drop_idx), y_full(drop_idx), z_full(drop_idx), 'bo', 'MarkerSize',10, 'MarkerFaceColor','b');

    for i = 1:size(drones,1)
        xi = max(1, min(size(model.H,2), round(drones(i,1))));
        yi = max(1, min(size(model.H,1), round(drones(i,2))));
        zDrone = drones(i,3) + model.H(yi,xi);

        if i == bestIdx
            markerColor = [1 0 1];
            markerSize = 9;
        else
            markerColor = [0 0.65 0];
            markerSize = 6;
        end

        hDrone = plot3(ax, drones(i,1), drones(i,2), zDrone, ...
            'o', ...
            'Color', markerColor, ...
            'MarkerFaceColor', markerColor, ...
            'MarkerSize', markerSize, ...
            'LineWidth', 1.5);
        hDrone.HitTest = 'off';
        hDrone.PickableParts = 'none';

        text(ax, drones(i,1), drones(i,2), zDrone + 18, ...
            sprintf('UAV %d', i), ...
            'Color', markerColor, ...
            'FontWeight', 'bold', ...
            'FontSize', 9, ...
            'BackgroundColor', [1 1 1], ...
            'Margin', 1, ...
            'HorizontalAlignment', 'center', ...
            'HitTest', 'off', ...
            'PickableParts', 'none');
    end

    plot3(ax, x_full(1), y_full(1), z_full(1), ...
        'mo', 'MarkerSize', 14, 'LineWidth', 2);

    try
        uistack(hPath, 'top');
    catch
    end
    drawnow limitrate;

    h = plot3(ax, x_full(1), y_full(1), z_full(1), ...
        'ms', 'MarkerFaceColor', 'm', 'MarkerSize', 10);

    for i = 1:length(x_full)
        set(h, 'XData', x_full(i), 'YData', y_full(i), 'ZData', z_full(i));
        drawnow;

        if i == pickup_idx
            lbl.Text = sprintf('Drone %d đang đến điểm bắt đầu', bestIdx);
            pause(1);
        elseif i == drop_idx
            lbl.Text = sprintf('Drone %d đang đến điểm kết thúc', bestIdx);
            pause(1);
        else
            pause(0.2);
        end
    end

    lbl.Text = sprintf('Hoàn tất chọn Drone %d', bestIdx);
end

% =========================================================================
function inside = isRelativePointInsideThreat(pointRel, H, threats, collision_margin, danger_margin)

xi = max(1, min(size(H, 2), round(pointRel(1))));
yi = max(1, min(size(H, 1), round(pointRel(2))));
zAbs = pointRel(3) + H(yi, xi);

dxy = hypot(pointRel(1) - threats(:, 1), pointRel(2) - threats(:, 2));
inside_collision = dxy <= threats(:, 4) + collision_margin & zAbs <= threats(:, 3) + collision_margin;
inside_danger = dxy <= threats(:, 4) + danger_margin & zAbs <= threats(:, 3) + danger_margin;
inside = any(inside_collision | inside_danger);

end

% =========================================================================
function showRunWarning(ax, lbl, dialogText, labelText)

lbl.Text = labelText;
fig = ancestor(ax, 'figure');
try
    uialert(fig, dialogText, 'Cảnh báo');
catch
    warndlg(dialogText, 'Cảnh báo');
end

end

% =========================================================================
function clearRunningFlag(ax)

data = ax.UserData;
data.isRunning = false;
ax.UserData = data;

end
