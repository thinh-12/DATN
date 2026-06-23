%
% Calculate path cost
%

function [cost, detail]=MyCost_SPSO(sol,model)

    J_inf = inf;
    n = model.n;
    H = model.H;

    % Input solution
    x=sol.x;
    y=sol.y;
    z=sol.z;

    % Start location
    xs=model.start(1);
    ys=model.start(2);
    zs=model.start(3);

    % Final location
    xf=model.end(1);
    yf=model.end(2);
    zf=model.end(3);

    x_all = [xs x xf];
    y_all = [ys y yf];
    z_all = [zs z zf];

    N = size(x_all,2); % Full path length

    % Altitude wrt sea level = z_relative + ground_level
    z_abs = zeros(1,N);
    for i = 1:N
        xi = min(max(round(x_all(i)), 1), size(H, 2));
        yi = min(max(round(y_all(i)), 1), size(H, 1));
        z_abs(i) = z_all(i) + H(yi, xi);
    end

    %============================================
    % J1 - Cost for 3D path length
    J1 = 0;
    for i = 1:N-1
        diff = [x_all(i+1) - x_all(i);y_all(i+1) - y_all(i);z_abs(i+1) - z_abs(i)];
        J1 = J1 + norm(diff);
    end

    %==============================================
    % J2 - threats/obstacles Cost

    % Threats/Obstacles
    threats = model.threats;
    threat_num = size(threats,1);

    drone_size = model.drone_size;
    collision_margin = model.collision_margin;
    danger_margin = model.danger_margin;

    J2 = 0;

    for j = 1:N-1
        P1 = [x_all(j), y_all(j), z_abs(j)];
        P2 = [x_all(j+1), y_all(j+1), z_abs(j+1)];

        edge_len = norm(P2 - P1);
        nMapSample = max(4, ceil(edge_len / 5));
        tMap = (0:nMapSample)' / nMapSample;
        mapPoints = P1 + tMap .* (P2 - P1);

        xIndex = round(mapPoints(:, 1));
        yIndex = round(mapPoints(:, 2));
        xIndex = min(max(xIndex, 1), size(H, 2));
        yIndex = min(max(yIndex, 1), size(H, 1));

        mapHeight = H(sub2ind(size(H), yIndex, xIndex));

        if any(mapPoints(:, 3) <= mapHeight + drone_size)
            J2 = J_inf;
            break;
        end

        for i = 1:threat_num
            threat = threats(i,:);

            % ===================== TINH CHI PHI DOAN BAY VOI THREAT =====================
            threat_cost = 0;

            if numel(threat) >= 4 && all(isfinite(threat(1:4)))
                threat_xy = threat(1:2);
                threat_z = threat(3);
                threat_radius = max(0, threat(4));

                collision_radius = threat_radius + collision_margin;
                danger_radius = threat_radius + danger_margin;
                collision_z = threat_z + collision_margin;
                danger_z = threat_z + danger_margin;

                % Khoang cach 2D tu tam threat den doan P1-P2.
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

                % Theo luat XYZ thong nhat: chi Inf khi cung luc vi pham XY va vi pham Z.
                if d_segment_xy <= danger_radius && ~(P1(3) > danger_z && P2(3) > danger_z)
                    edge_len = norm(P2 - P1);
                    nSample = max(4, ceil(edge_len / 15));
                    t = (0:nSample)' / nSample;

                    P = P1 + t .* (P2 - P1);
                    d_xy = sqrt((P(:,1) - threat_xy(1)).^2 + (P(:,2) - threat_xy(2)).^2);
                    z_uav = P(:,3);

                    xy_collision = d_xy <= collision_radius;
                    z_collision = z_uav <= collision_z;

                    if any(xy_collision & z_collision)
                        threat_cost = J_inf;
                    else
                        inside_danger = d_xy <= danger_radius & z_uav <= danger_z;

                        if any(inside_danger)
                            xy_penalty = danger_radius - d_xy(inside_danger);
                            z_penalty = danger_z - z_uav(inside_danger);

                            % Keep the old XY penalty scale, but gate it by finite threat height and add
                            % a small vertical term so lower samples are worse than samples near the top.
                            threat_cost = max(xy_penalty) + max(z_penalty) / max(1, danger_margin);
                        end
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
            break;
        end
    end

    %==============================================
    % J3 - Altitude cost
    % Note: In this calculation, z, zmin & zmax are heights with respect to the ground
    zmax = model.zmax;
    zmin = model.zmin;
    J3 = 0;
    for i=1:n
        if z(i) < zmin
            J3_node = J_inf;
        elseif z(i) > zmax
            J3_node = (z(i) - zmax)^2;
        else
            J3_node = abs(z(i) - (zmax + zmin)/2);
        end

        J3 = J3 + J3_node;
    end

    %==============================================
    % J4 - Smooth cost
    J4 = 0;
    turning_max = 45;
    climb_max = 45;
    for i = 1:N-2

        % Projection of line segments to Oxy ~ (x,y,0)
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

        climb_angle1 = atan2d(z_abs(i+1) - z_abs(i),norm(segment1_proj));
        climb_angle2 = atan2d(z_abs(i+2) - z_abs(i+1),norm(segment2_proj));

        turning_angle = atan2d(norm(cross(segment1_proj,segment2_proj)),dot(segment1_proj,segment2_proj));

        if abs(turning_angle) > turning_max
            J4 = J4 + abs(turning_angle);
        end
        if abs(climb_angle2 - climb_angle1) > climb_max
            J4 = J4 + abs(climb_angle2 - climb_angle1);
        end

    end

    %============================================
    % Weight coeffcients
    b1 = 1;
    b2 = 1;
    b3 = 1;
    b4 = 1;
    % Overall cost
    cost = b1*J1 + b2*J2 + b3*J3 + b4*J4;
    detail = makeCostDetailSPSO(J1, J2, J3, J4, b1, b2, b3, b4, cost);
end

function detail = makeCostDetailSPSO(J1, J2, J3, J4, b1, b2, b3, b4, totalCost)

detail = struct();
detail.cost_name = 'SPSO';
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
