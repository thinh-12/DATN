function info = EvaluateThreatSimple(model)
%EVALUATETHREATSIMPLE Build Dijkstra seed path for SPSO.
%
% Pipeline theo bao cao:
% model,H,start,end -> chuan hoa Z -> chon threat trong corridor
% -> dung lang tru day hinh thoi -> sinh candidate node
% -> graph co canh tinh bang MyCost_OTP -> Dijkstra hai huong
% -> kiem tra lai path -> doi sang seed SPSO.

H = model.H;
startInput = model.start(:)';
goalInput = model.end(:)';

corridorRange = model.dijkstra_corridor;
threatClearance = model.dijkstra_threat_boundary_clearance;
mergeDistance = model.dijkstra_merge_distance;
verticalLevelCount = model.dijkstra_vertical_intermediate_count;
minRelZ = model.dijkstra_min_rel_z;
danger_margin = model.danger_margin;

% Chuan hoa start/end theo dung format dau vao hien tai cua model.
startAbs = startInput(1:3);
goalAbs = goalInput(1:3);
if logical(model.input_z_is_relative)
    startAbs(3) = sampleGroundZ(startAbs(1:2), H) + startAbs(3);
    goalAbs(3) = sampleGroundZ(goalAbs(1:2), H) + goalAbs(3);
end
startAbs(3) = max(startAbs(3), sampleGroundZ(startAbs(1:2), H) + minRelZ);
goalAbs(3) = max(goalAbs(3), sampleGroundZ(goalAbs(1:2), H) + minRelZ);
%%
% Khoi tao info output theo format cu.
info = struct();
info.best_position = [];
info.best_path_xyz = [];
info.best_path_xy = [];
info.best_path_z_rel = [];
info.selected_nodes_xyz = [];
info.selected_nodes_xy = [];
info.selected_nodes_z_rel = [];
info.spso_seed = struct('r', [], 'psi', [], 'phi', []);
info.selected_segment_spherical_table = table();
info.path_is_valid = false;
info.path_mycost_is_finite = false;
info.best_mode = '';
info.dijkstra_cost = inf;
info.n = 0;
info.nIntermediate = 0;
info.numThreat = 0;
info.numCluster = 0;
info.input_start_raw = startInput(1:3);
info.input_end_raw = goalInput(1:3);
info.start_abs = startAbs;
info.end_abs = goalAbs;
info.evaluate_file = mfilename('fullpath');

threats = model.threats;

% Neu start/end nam trong vung va cham voi threat thi nang Z len mat an toan.
for i = 1:size(threats, 1)
    dxy = norm(startAbs(1:2) - threats(i, 1:2));
    collision_radius = max(0, threats(i, 4)) + model.collision_margin;
    danger_z = threats(i, 3) + danger_margin;
    if dxy <= collision_radius && startAbs(3) <= danger_z
        startAbs(3) = danger_z;
    end

    dxy = norm(goalAbs(1:2) - threats(i, 1:2));
    if dxy <= collision_radius && goalAbs(3) <= danger_z
        goalAbs(3) = danger_z;
    end
end

info.start_abs = startAbs;
info.end_abs = goalAbs;

straightPath = [startAbs; goalAbs];
if norm(goalAbs(1:2) - startAbs(1:2)) < eps
    info = finalizePathInfo(info, straightPath, H, model, ...
        'straight_same_start_end', true);
    return;
end

if isempty(threats)
    info = finalizePathInfo(info, straightPath, H, model, ...
        'straight_no_threat', true);
    return;
end

startXY = startAbs(1:2);
goalXY = goalAbs(1:2);
mainDirection = (goalXY - startXY) / norm(goalXY - startXY);
normalDirection = [-mainDirection(2), mainDirection(1)];

% Chon threat nam trong corridor quanh duong bay start-goal.
P = threats(:, 1:2);
AB = goalXY - startXY;
den = dot(AB, AB);

if den < eps
    t = zeros(size(P, 1), 1);
    d = sqrt(sum((P - startXY).^2, 2));
else
    AP = P - startXY;
    t = (AP * AB(:)) / den;
    t = max(0, min(1, t));
    projection = startXY + t .* AB;
    d = sqrt(sum((P - projection).^2, 2));
end

keep = d <= corridorRange;
if any(keep)
    radius = max(3, threats(keep, 4));
    extra = [];
    if size(threats, 2) > 4
        extra = threats(keep, 5:end);
    end

    selectedThreats = [threats(keep, 1:3), radius, t(keep), d(keep), extra];
    [~, order] = sort(selectedThreats(:, 5), 'ascend');
    selectedThreats = selectedThreats(order, :);
else
    selectedThreats = [];
end
info.numThreat = size(selectedThreats, 1);

if isempty(selectedThreats)
    info = finalizePathInfo(info, straightPath, H, model, ...
        'straight_no_corridor_threat', true);
    return;
end

% Dung cac lang tru day hinh thoi quanh threat va sinh node ung vien.
prisms = cell(size(selectedThreats, 1), 1);
candidateNodes = zeros(0, 3);

for k = 1:size(selectedThreats, 1)
    C = selectedThreats(k, 1:2);
    threatTopZ = selectedThreats(k, 3);
    threatRadius = max(3, selectedThreats(k, 4));
    diamondRadius = threatRadius + threatClearance;

    baseXY = [
        C + diamondRadius * mainDirection
        C + diamondRadius * normalDirection
        C - diamondRadius * mainDirection
        C - diamondRadius * normalDirection
    ];

    baseXY(:, 1) = min(max(baseXY(:, 1), 1), size(H, 2));
    baseXY(:, 2) = min(max(baseXY(:, 2), 1), size(H, 1));

    baseZ = zeros(4, 1);
    for p = 1:4
        baseZ(p) = sampleGroundZ(baseXY(p, :), H) + minRelZ;
    end

    zTop = max(threatTopZ + danger_margin, max(baseZ) + minRelZ);
    top3 = [baseXY, zTop * ones(4, 1)];
    base3 = [baseXY, baseZ];

    levelCount = verticalLevelCount + 2;
    oneNodes = zeros(4 * levelCount, 3);
    idx = 0;
    for p = 1:4
        zLevels = linspace(baseZ(p), zTop, levelCount);
        for q = 1:levelCount
            idx = idx + 1;
            oneNodes(idx, :) = [baseXY(p, :), zLevels(q)];
        end
    end

    prism = struct();
    prism.C = C;
    prism.R = diamondRadius;
    prism.threatRadius = threatRadius;
    prism.threatRow = selectedThreats(k, 1:min(size(selectedThreats, 2), 4));
    prism.u = mainDirection;
    prism.nvec = normalDirection;
    prism.baseXY = baseXY;
    prism.topXY = baseXY;
    prism.baseZ = baseZ;
    prism.zBottom = min(baseZ);
    prism.zBottomMax = max(baseZ);
    prism.threatTopZ = threatTopZ;
    prism.zTop = zTop;
    prism.zGroundCenter = sampleGroundZ(C, H);
    prism.base3 = base3;
    prism.top3 = top3;
    prism.nodes = oneNodes;
    prism.nodeLevel = [(repelem((1:4)', levelCount)), repmat((0:levelCount-1)', 4, 1)];
    prism.xmin = min(baseXY(:, 1));
    prism.xmax = max(baseXY(:, 1));
    prism.ymin = min(baseXY(:, 2));
    prism.ymax = max(baseXY(:, 2));
    prisms{k} = prism;

    candidateNodes = [candidateNodes; oneNodes]; %#ok<AGROW>
end

if ~isempty(candidateNodes)
    candidateNodes = unique(candidateNodes, 'rows', 'stable');
end

if isempty(candidateNodes)
    info = finalizePathInfo(info, straightPath, H, model, ...
        'invalid_no_candidate_node', false);
    return;
end

% Gom cac threat co lang tru cham nhau thanh cluster.
nPrism = numel(prisms);
clusters = {};
if nPrism > 0
    parent = 1:nPrism;

    for i = 1:nPrism
        for j = i+1:nPrism
            centerDistance = norm(prisms{i}.C - prisms{j}.C);
            limitDistance = prisms{i}.R + prisms{j}.R + mergeDistance;
            if centerDistance <= limitDistance
                ri = findRoot(parent, i);
                rj = findRoot(parent, j);
                if ri ~= rj
                    parent(rj) = ri;
                end
            end
        end
    end

    root = zeros(1, nPrism);
    for i = 1:nPrism
        root(i) = findRoot(parent, i);
    end

    uniqueRoot = unique(root, 'stable');
    clusters = cell(numel(uniqueRoot), 1);
    for c = 1:numel(uniqueRoot)
        clusters{c} = find(root == uniqueRoot(c));
    end
end

info.numCluster = numel(clusters);

% Export visualization data for TEST_EvaluateBestPath plotting.
info.selected_threats = selectedThreats;
info.threats_on_way = selectedThreats(:, 1:min(size(selectedThreats, 2), 4));
info.prisms = prisms;
info.nodes_xyz = candidateNodes;
info.candidate_nodes_xyz = candidateNodes;
info.prism_node_count = cellfun(@(pr) size(pr.nodes, 1), prisms(:));
info.clusters = clusters;

graphNodes = [startAbs; candidateNodes; goalAbs];
info.graph_nodes_xyz = graphNodes;

% Build graph day du, chi giu canh co cost huu han theo MyCost_OTP.
nGraphNode = size(graphNodes, 1);
maxEdge = nGraphNode * (nGraphNode - 1) / 2;
graphEdges = zeros(maxEdge, 2);
graphEdgeCost = zeros(maxEdge, 1);
edgeCount = 0;

for i = 1:nGraphNode-1
    for j = i+1:nGraphNode
        if norm(graphNodes(j, :) - graphNodes(i, :)) < 1e-9
            continue;
        end

        c = MyCost_OTP(graphNodes(i, :), graphNodes(j, :), H, model);
        if isfinite(c)
            edgeCount = edgeCount + 1;
            graphEdges(edgeCount, :) = [i j];
            graphEdgeCost(edgeCount) = c;
        end
    end
end

graphEdges = graphEdges(1:edgeCount, :);
graphEdgeCost = graphEdgeCost(1:edgeCount);

[pathIndex, dijkstraCost] = runBidirectionalDijkstra( ...
    graphEdges, graphEdgeCost, graphNodes, 1, size(graphNodes, 1), startAbs, goalAbs);
if isempty(pathIndex) || ~isfinite(dijkstraCost)
    info = finalizePathInfo(info, straightPath, H, model, ...
        'invalid_bidirectional_dijkstra_failed', false);
    return;
end

pathIndex = pathIndex(:);
dijkstraPath = graphNodes(pathIndex, :);

info = finalizePathInfo(info, dijkstraPath, H, model, ...
    'bidirectional_dijkstra_mycost_otp_nodes', true);

end

% =========================================================================
function z = sampleGroundZ(pointXY, H)

x = min(max(round(pointXY(1)), 1), size(H, 2));
y = min(max(round(pointXY(2)), 1), size(H, 1));
z = H(y, x);

end

% =========================================================================
function zRel = xyzToRelativeZ(pathXYZ, H)

zRel = zeros(size(pathXYZ, 1), 1);
for i = 1:size(pathXYZ, 1)
    zRel(i) = pathXYZ(i, 3) - sampleGroundZ(pathXYZ(i, 1:2), H);
end

end

% =========================================================================
function r = findRoot(parent, i)

r = i;
while parent(r) ~= r
    r = parent(r);
end

end

% =========================================================================
function [pathIndex, bestCost] = runBidirectionalDijkstra(edges, edgeCost, graphNodes, startId, goalId, startAbs, goalAbs)

pathIndex = [];
bestCost = inf;
nodeCount = size(graphNodes, 1);
directionPenalty = 1000;

if isempty(edges)
    return;
end

neighbors = cell(nodeCount, 1);
costs = cell(nodeCount, 1);
for e = 1:size(edges, 1)
    a = edges(e, 1);
    b = edges(e, 2);
    c = edgeCost(e);
    neighbors{a}(end + 1, 1) = b;
    costs{a}(end + 1, 1) = c;
    neighbors{b}(end + 1, 1) = a;
    costs{b}(end + 1, 1) = c;
end

distF = inf(nodeCount, 1);
distB = inf(nodeCount, 1);
parentF = zeros(nodeCount, 1);
parentB = zeros(nodeCount, 1);
openF = false(nodeCount, 1);
openB = false(nodeCount, 1);
closedF = false(nodeCount, 1);
closedB = false(nodeCount, 1);

distF(startId) = 0;
distB(goalId) = 0;
openF(startId) = true;
openB(goalId) = true;

bestStartNode = 0;
bestGoalNode = 0;

while any(openF) && any(openB)
    [minF, uF] = minOpen(openF, distF);
    [minB, uB] = minOpen(openB, distB);

    if minF + minB >= bestCost
        break;
    end

    if minF <= minB
        u = uF;
        openF(u) = false;
        if closedF(u)
            continue;
        end
        closedF(u) = true;

        if closedB(u) && distF(u) + distB(u) < bestCost
            bestCost = distF(u) + distB(u);
            bestStartNode = u;
            bestGoalNode = u;
        end

        nb = neighbors{u};
        cs = costs{u};
        for k = 1:numel(nb)
            v = nb(k);
            stepCost = cs(k) + endpointDirectionPenalty(graphNodes, u, v, goalAbs, directionPenalty);
            alt = distF(u) + stepCost;
            if alt < distF(v)
                distF(v) = alt;
                parentF(v) = u;
                openF(v) = true;
            end
            if isfinite(distB(v)) && alt + distB(v) < bestCost
                bestCost = alt + distB(v);
                bestStartNode = u;
                bestGoalNode = v;
            end
        end
    else
        u = uB;
        openB(u) = false;
        if closedB(u)
            continue;
        end
        closedB(u) = true;

        if closedF(u) && distB(u) + distF(u) < bestCost
            bestCost = distB(u) + distF(u);
            bestStartNode = u;
            bestGoalNode = u;
        end

        nb = neighbors{u};
        cs = costs{u};
        for k = 1:numel(nb)
            v = nb(k);
            stepCost = cs(k) + endpointDirectionPenalty(graphNodes, u, v, startAbs, directionPenalty);
            alt = distB(u) + stepCost;
            if alt < distB(v)
                distB(v) = alt;
                parentB(v) = u;
                openB(v) = true;
            end
            if isfinite(distF(v)) && alt + distF(v) < bestCost
                bestCost = alt + distF(v);
                bestStartNode = v;
                bestGoalNode = u;
            end
        end
    end
end

if ~isfinite(bestCost) || bestStartNode == 0 || bestGoalNode == 0
    return;
end

pathA = traceParentForward(parentF, startId, bestStartNode);
pathB = traceParentBackward(parentB, bestGoalNode, goalId);

if isempty(pathA) || isempty(pathB)
    pathIndex = [];
elseif pathA(end) == pathB(1)
    pathIndex = [pathA; pathB(2:end)];
else
    pathIndex = [pathA; pathB];
end

end
% =========================================================================
function penalty = endpointDirectionPenalty(graphNodes, fromId, toId, targetAbs, penaltyValue)

fromDistance = norm(graphNodes(fromId, 1:2) - targetAbs(1:2));
toDistance = norm(graphNodes(toId, 1:2) - targetAbs(1:2));

if toDistance > fromDistance
    penalty = penaltyValue;
else
    penalty = 0;
end

end
% =========================================================================
function [value, idx] = minOpen(openMask, dist)

candidate = find(openMask);
if isempty(candidate)
    value = inf;
    idx = 0;
    return;
end

[value, loc] = min(dist(candidate));
idx = candidate(loc);

end

% =========================================================================
function path = traceParentForward(parent, startId, nodeId)

path = nodeId;
while path(1) ~= startId
    p = parent(path(1));
    if p == 0
        path = [];
        return;
    end
    path = [p; path]; %#ok<AGROW>
end

end

% =========================================================================
function path = traceParentBackward(parent, nodeId, goalId)

path = nodeId;
while path(end) ~= goalId
    p = parent(path(end));
    if p == 0
        path = [];
        return;
    end
    path = [path; p]; %#ok<AGROW>
end

end

% =========================================================================
function info = finalizePathInfo(info, pathXYZ, H, costModel, modeName, allowSeed)

if isempty(pathXYZ)
    pathXYZ = [info.start_abs; info.end_abs];
end

pathXYZ = pathXYZ(:, 1:3);
pathXYZ(1, :) = info.start_abs;
pathXYZ(end, :) = info.end_abs;

edgeCount = max(0, size(pathXYZ, 1) - 1);
edgeCost = zeros(edgeCount, 1);
edgeLength = zeros(edgeCount, 1);
edgeFinite = true(edgeCount, 1);

for e = 1:edgeCount
    edgeLength(e) = norm(pathXYZ(e + 1, :) - pathXYZ(e, :));
    edgeCost(e) = MyCost_OTP(pathXYZ(e, :), pathXYZ(e + 1, :), H, costModel);
    edgeFinite(e) = isfinite(edgeCost(e));
end

pathIsFinite = all(edgeFinite);
pathCost = sum(edgeCost(edgeFinite));
if ~pathIsFinite
    pathCost = inf;
end

zRel = xyzToRelativeZ(pathXYZ, H);

info.best_position = pathXYZ;
info.best_path_xyz = pathXYZ;
info.best_path_xy = pathXYZ(:, 1:2);
info.best_path_z_rel = zRel;
info.selected_nodes_xyz = pathXYZ;
info.selected_nodes_xy = pathXYZ(:, 1:2);
info.selected_nodes_z_rel = zRel;
info.dijkstra_path_xyz = pathXYZ;
info.dijkstra_path_xy = pathXYZ(:, 1:2);
info.dijkstra_path_z_rel = zRel;
info.best_mode = modeName;
info.path_mycost_is_finite = pathIsFinite;
info.path_is_valid = logical(allowSeed && pathIsFinite);
info.dijkstra_cost = pathCost;
info.n = size(pathXYZ, 1);
info.nIntermediate = max(0, size(pathXYZ, 1) - 2);

if info.path_is_valid
    [seed, segmentTable] = CartToSpherical_SPSO(pathXYZ, []);
    info.spso_seed = seed;
    info.selected_segment_spherical_table = segmentTable;
    info.nSphericalSegment = numel(seed.r);
else
    emptySeed = struct('r', [], 'psi', [], 'phi', []);
    info.spso_seed = emptySeed;
    info.selected_segment_spherical_table = table();
    info.nSphericalSegment = 0;
end

end











