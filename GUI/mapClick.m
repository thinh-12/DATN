function mapClick(ax, lbl, event)

if isempty(ax.UserData.H)
    lbl.Text = 'Trạng thái: Hãy tải bản đồ trước';
    return;
end

if isempty(ax.UserData.mode)
    lbl.Text = 'Trạng thái: Hãy chọn chế độ trước khi bấm trên bản đồ';
    return;
end

H = ax.UserData.H;
pt = event.IntersectionPoint;
xi = max(1, min(size(H, 2), round(pt(1))));
yi = max(1, min(size(H, 1), round(pt(2))));

zRel = 10;
zPlot = H(yi, xi) + zRel;
pointAbs = [xi yi zPlot];
modeName = ax.UserData.mode;
threats = ax.UserData.threats;
collision_margin = ax.UserData.collision_margin;
danger_margin = ax.UserData.danger_margin;

dxy = hypot(pointAbs(1) - threats(:, 1), pointAbs(2) - threats(:, 2));
inside_collision = dxy <= threats(:, 4) + collision_margin & pointAbs(3) <= threats(:, 3) + collision_margin;
inside_danger = dxy <= threats(:, 4) + danger_margin & pointAbs(3) <= threats(:, 3) + danger_margin;
insideThreat = any(inside_collision | inside_danger);

if insideThreat
    if strcmp(modeName, 'start')
        dialogText = 'Điểm bắt đầu nằm trong vùng va chạm, vui lòng chọn lại';
        labelText = 'Cảnh báo';
    else
        dialogText = 'Điểm kết thúc nằm trong vùng va chạm, vui lòng chọn lại';
        labelText = 'Cảnh báo';
    end

    fig = ancestor(ax, 'figure');
    try
        uialert(fig, dialogText, 'Cảnh báo');
    catch
        warndlg(dialogText, 'Cảnh báo');
    end

    lbl.Text = labelText;
    ax.UserData.mode = '';
    return;
end

switch modeName
    case 'start'
        ax.UserData.start = [xi yi zRel];
        if ~isempty(ax.UserData.hStart) && isvalid(ax.UserData.hStart)
            delete(ax.UserData.hStart);
        end
        ax.UserData.hStart = plot3(ax, xi, yi, zPlot, 'o', ...
            'MarkerSize', 10, ...
            'MarkerFaceColor', 'r', ...
            'MarkerEdgeColor', 'k');
        lbl.Text = sprintf('Trạng thái: Đã chọn điểm bắt đầu tại (%d, %d, %.2f)', ...
            xi, yi, zPlot);

    case 'end'
        ax.UserData.end = [xi yi zRel];
        if ~isempty(ax.UserData.hEnd) && isvalid(ax.UserData.hEnd)
            delete(ax.UserData.hEnd);
        end
        ax.UserData.hEnd = plot3(ax, xi, yi, zPlot, 'o', ...
            'MarkerSize', 10, ...
            'MarkerFaceColor', 'b', ...
            'MarkerEdgeColor', 'k');
        lbl.Text = sprintf('Trạng thái: Đã chọn điểm kết thúc (%d, %d, %.2f)', ...
            xi, yi, zPlot);
end

ax.UserData.mode = '';

end
