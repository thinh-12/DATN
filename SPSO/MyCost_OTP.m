function [cost, detail] = MyCost_OTP(P1, P2, H, model)
% MyCost_OTP
% Tinh cost cho dung mot canh bay P1 -> P2 theo XYZ.
% Canh chi Inf khi cung luc vi pham XY va vi pham Z voi threat.

J_inf = inf;
cost = J_inf;
detail = makeCostDetailOTP(0, 0, 0, 0, 1, 10, 10, 0, cost);

if nargin >= 2 && isempty(P2) && size(P1, 2) >= 3 && size(P1, 1) >= 2
    [cost, detail] = MyCost_OTP_Path(P1(:, 1:3), H, model);
    return;
end

P1 = double(P1(:)');
P2 = double(P2(:)');

if numel(P1) < 3 || numel(P2) < 3 || any(~isfinite(P1(1:3))) || any(~isfinite(P2(1:3)))
    return;
end

threats = model.threats;

segmentThreats = threats;

drone_size = model.drone_size;
collision_margin = model.collision_margin;
danger_margin = model.danger_margin;

J1 = norm(P2(1:3) - P1(1:3));
J2 = 0;
J3 = 0;

H = double(H);
edge_len = norm(P2(1:3) - P1(1:3));
nMapSample = max(4, ceil(edge_len / 5));
tMap = (0:nMapSample)' / nMapSample;
mapPoints = P1(1:3) + tMap .* (P2(1:3) - P1(1:3));

xIndex = round(mapPoints(:, 1));
yIndex = round(mapPoints(:, 2));
xIndex = min(max(xIndex, 1), size(H, 2));
yIndex = min(max(yIndex, 1), size(H, 1));

mapHeight = H(sub2ind(size(H), yIndex, xIndex));

if any(mapPoints(:, 3) <= mapHeight + drone_size)
    cost = J_inf;
    detail = makeCostDetailOTP(J1, J_inf, J3, 0, 1, 10, 10, 0, cost);
    return;
end

zmin = model.zmin;
zmax = model.zmax;
zRel = mapPoints(:, 3) - mapHeight;
for k = 1:numel(zRel)
    if zRel(k) < zmin
        J3 = J_inf;
        break;
    elseif zRel(k) > zmax
        J3 = J3 + (zRel(k) - zmax)^2;
    else
        J3 = J3 + abs(zRel(k) - (zmax + zmin) / 2);
    end
end

if ~isfinite(J3)
    cost = J_inf;
    detail = makeCostDetailOTP(J1, J2, J3, 0, 1, 10, 10, 0, cost);
    return;
end

for i = 1:size(segmentThreats, 1)
    threat = segmentThreats(i, :);

    if numel(threat) < 4 || any(~isfinite(threat(1:4)))
        continue;
    end

    threat_xy = threat(1:2);
    threat_z = threat(3);
    threat_radius = max(0, threat(4));

    collision_radius = threat_radius + collision_margin;
    danger_radius = threat_radius + danger_margin;
    collision_z = threat_z + collision_margin;
    danger_z = threat_z + danger_margin;

    AB = P2(1:2) - P1(1:2);
    denom = dot(AB, AB);
    if denom < eps
        d_segment_xy = norm(threat_xy - P1(1:2));
    else
        tau = dot(threat_xy - P1(1:2), AB) / denom;
        tau = max(0, min(1, tau));
        proj = P1(1:2) + tau * AB;
        d_segment_xy = norm(threat_xy - proj);
    end

    if d_segment_xy > danger_radius || (P1(3) > danger_z && P2(3) > danger_z)
        threat_cost = 0;
    else
        edge_len = norm(P2(1:3) - P1(1:3));
        nSample = max(4, ceil(edge_len / 15));
        t = (0:nSample)' / nSample;
        P = P1(1:3) + t .* (P2(1:3) - P1(1:3));
        d_xy = sqrt((P(:, 1) - threat_xy(1)).^2 + (P(:, 2) - threat_xy(2)).^2);
        z_uav = P(:, 3);

        xy_collision = d_xy <= collision_radius;
        z_collision = z_uav <= collision_z;

        if any(xy_collision & z_collision)
            threat_cost = J_inf;
        else
            inside_danger = d_xy <= danger_radius & z_uav <= danger_z;
            if any(inside_danger)
                xy_penalty = danger_radius - d_xy(inside_danger);
                z_penalty = danger_z - z_uav(inside_danger);
                threat_cost = max(xy_penalty) + max(z_penalty) / max(1, danger_margin);
            else
                threat_cost = 0;
            end
        end
    end

    if ~isfinite(threat_cost)
        J2 = J_inf;
        break;
    end

    J2 = J2 + threat_cost;
end

if ~isfinite(J2)
    cost = J_inf;
    detail = makeCostDetailOTP(J1, J2, J3, 0, 1, 10, 10, 0, cost);
    return;
end

b1 = 1;
b2 = 10;
b3 = 10;
b4 = 1;
cost = b1 * J1 + b2 * J2 + b3 * J3;
detail = makeCostDetailOTP(J1, J2, J3, 0, b1, b2, b3, b4, cost);

end

function [cost, detail] = MyCost_OTP_Path(pathXYZ, H, model)

J_inf = inf;
pathXYZ = double(pathXYZ(:, 1:3));

b1 = 1;
b2 = 1;
b3 = 1;
b4 = 1;

J1 = 0;
J2 = 0;
J3 = 0;

for e = 1:size(pathXYZ, 1)-1
    [edgeCost, edgeDetail] = MyCost_OTP(pathXYZ(e, :), pathXYZ(e + 1, :), H, model);

    J1 = J1 + edgeDetail.J1_length;
    J2 = J2 + edgeDetail.J2_safety;
    J3 = J3 + edgeDetail.J3_altitude;

    if ~isfinite(edgeCost)
        cost = J_inf;
        detail = makeCostDetailOTP(J1, J2, J3, 0, b1, b2, b3, b4, cost);
        return;
    end
end

J4 = calculateSmoothCostOTP(pathXYZ);
cost = b1 * J1 + b2 * J2 + b3 * J3 + b4 * J4;
detail = makeCostDetailOTP(J1, J2, J3, J4, b1, b2, b3, b4, cost);

end

function J4 = calculateSmoothCostOTP(pathXYZ)

% Same smooth-cost rule as MyCost_SPSO.
J4 = 0;
turning_max = 45;
climb_max = 45;

x_all = pathXYZ(:, 1)';
y_all = pathXYZ(:, 2)';
z_abs = pathXYZ(:, 3)';
N = size(pathXYZ, 1);

for i = 1:N-2
    for j = i:-1:1
        segment1_proj = [x_all(j+1); y_all(j+1); 0] - [x_all(j); y_all(j); 0];
        if nnz(segment1_proj) ~= 0
            break;
        end
    end

    for j = i:N-2
        segment2_proj = [x_all(j+2); y_all(j+2); 0] - [x_all(j+1); y_all(j+1); 0];
        if nnz(segment2_proj) ~= 0
            break;
        end
    end

    climb_angle1 = atan2d(z_abs(i+1) - z_abs(i), norm(segment1_proj));
    climb_angle2 = atan2d(z_abs(i+2) - z_abs(i+1), norm(segment2_proj));
    turning_angle = atan2d(norm(cross(segment1_proj, segment2_proj)), dot(segment1_proj, segment2_proj));

    if abs(turning_angle) > turning_max
        J4 = J4 + abs(turning_angle);
    end
    if abs(climb_angle2 - climb_angle1) > climb_max
        J4 = J4 + abs(climb_angle2 - climb_angle1);
    end
end

end

function detail = makeCostDetailOTP(J1, J2, J3, J4, b1, b2, b3, b4, totalCost)

detail = struct();
detail.cost_name = 'Dijkstra_OTP';
detail.J1_length = J1;
detail.J2_safety = J2;
detail.J3_altitude = J3;
detail.J4_smooth = J4;
detail.b1 = b1;
detail.b2 = b2;
detail.b3 = b3;
detail.b4 = b4;
detail.WJ1 = b1 * J1;
detail.WJ2 = b2 * J2;
detail.WJ3 = b3 * J3;
detail.WJ4 = b4 * J4;
detail.total_cost = totalCost;
detail.is_finite = isfinite(totalCost);

end
