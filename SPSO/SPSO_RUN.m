function [BestPosition, BestCost, spso, model] = SPSO_RUN(model, info)
%SPSO_RUN Toi uu duong Dijkstra bang SPSO tren toa do cau.
%
% Dijkstra chi chay mot lan trong EvaluateThreatSimple de tao path goc.
% SPSO_RUN tao nPop bien the quanh path goc do, moi bien the la mot
% particle ban dau cua SPSO.

H = model.H;
pathSeedXYZ = info.selected_nodes_xyz(:, 1:3);
startAbs = pathSeedXYZ(1, :);
endAbs = pathSeedXYZ(end, :);

model.dijkstra_info = info;
model.dijkstra_path_xyz = pathSeedXYZ;
model.dijkstra_path_xy = pathSeedXYZ(:, 1:2);
model.dijkstra_path_z_rel = xyzToRelativeZLocal(pathSeedXYZ, H);

seedFull = info.spso_seed;
nVar = max(0, numel(seedFull.r) - 1);
model.n = nVar;

modelCost = model;
modelCost.start = startAbs;
modelCost.end = endAbs;
modelCost.start(3) = startAbs(3) - sampleGroundZLocal(startAbs(1:2), H);
modelCost.end(3) = endAbs(3) - sampleGroundZLocal(endAbs(1:2), H);
modelCost.n = nVar;

CostFunction = @(sol) MyCost_SPSO(sol, modelCost);

if nVar == 0
    solCost = struct('x', [], 'y', [], 'z', []);
    BestPosition = pathSeedXYZ;
    BestCost = CostFunction(solCost);

    spso = struct();
    spso.best_sol = struct('r', [], 'psi', [], 'phi', []);
    spso.best_cost = BestCost;
    spso.best_path_xyz = BestPosition;
    spso.best_path_xy = BestPosition(:, 1:2);
    spso.best_path_z_rel = model.dijkstra_path_z_rel;
    spso.BestCost = BestCost;
    spso.BestCostHistory = BestCost;
    spso.initial_path_xyz = pathSeedXYZ;
    spso.initial_cost = BestCost;
    spso.particle_count = 1;
    spso.MaxIt = 0;
    spso.cost_function = 'MyCost_SPSO';

    model = attachSPSOResultLocal(model, spso, BestPosition, spso.best_path_z_rel);
    return;
end

VarSize = [1 nVar];
AngleRange = pi / 2;

basePosition.r = seedFull.r(1:nVar);
basePosition.psi = seedFull.psi(1:nVar);
basePosition.phi = seedFull.phi(1:nVar);

pathDistance = norm(endAbs - startAbs);
VarMin.r = zeros(VarSize);
VarMax.r = max(2 * pathDistance / nVar, max(basePosition.r) * 1.5) * ones(VarSize);
VarMin.psi = basePosition.psi - AngleRange;
VarMax.psi = basePosition.psi + AngleRange;
VarMin.phi = basePosition.phi - AngleRange;
VarMax.phi = basePosition.phi + AngleRange;

alpha = 0.5;
VelMax.r = alpha * (VarMax.r - VarMin.r);
VelMin.r = -VelMax.r;
VelMax.psi = alpha * (VarMax.psi - VarMin.psi);
VelMin.psi = -VelMax.psi;
VelMax.phi = alpha * (VarMax.phi - VarMin.phi);
VelMin.phi = -VelMax.phi;

MaxIt = max(0, round(model.MaxIt));
w = model.spso_w;
wdamp = model.spso_wdamp;
c1 = model.spso_c1;
c2 = model.spso_c2;

if isfield(model, 'spso_npop') && ~isempty(model.spso_npop)
    nPop = max(1, round(model.spso_npop));
else
    nPop = 10;
end

empty_particle.Position = [];
empty_particle.Velocity = [];
empty_particle.Cost = [];
empty_particle.PathXYZ = [];
empty_particle.Best.Position = [];
empty_particle.Best.Cost = [];
empty_particle.Best.PathXYZ = [];
particle = repmat(empty_particle, nPop, 1);

GlobalBest.Cost = inf;
GlobalBest.Position = [];
GlobalBest.PathXYZ = [];
initialBestIndex = 1;

baseSeedCost = pathCostByMyCostSPSOLocal(pathSeedXYZ, CostFunction, H);
variantCost = inf(nPop, 1);
variantAlpha = zeros(nPop, 1);
variantBeta = zeros(nPop, 1);
variantSide = strings(nPop, 1);
fallbackCount = 0;
invalidAttemptCount = 0;

maxShiftXY = max(2, 0.35 * max(1, model.dijkstra_threat_boundary_clearance));
maxShiftZ = max(1, 0.20 * max(1, model.zmax - model.zmin));
maxRetry = 5;


for i = 1:nPop
    path_i = pathSeedXYZ;
    alpha_i = 0;
    beta_i = 0;

    if i == 1
        variantSide(i) = "base";
    else
        side = 2 * mod(i, 2) - 1;
        level = ceil((i - 1) / 2);
        alpha_i = side * maxShiftXY * min(1, level / max(1, ceil((nPop - 1) / 2)));
        beta_i = maxShiftZ * sin(2 * pi * (i - 1) / max(1, nPop - 1));
        variantSide(i) = ternarySideLocal(side);
    end

    accepted = false;
    for attempt = 1:maxRetry
        if i > 1
            shrink = 0.5^(attempt - 1);
            path_i = makeVariantPathLocal(pathSeedXYZ, H, model, alpha_i * shrink, beta_i * shrink, i, attempt);
        end

        if pathIsFiniteByMyCostOTPLocal(path_i, H, model)
            accepted = true;
            variantAlpha(i) = alpha_i * 0.5^(attempt - 1);
            variantBeta(i) = beta_i * 0.5^(attempt - 1);
            break;
        end

        invalidAttemptCount = invalidAttemptCount + 1;
    end

    if ~accepted
        path_i = pathSeedXYZ;
        fallbackCount = fallbackCount + 1;
        variantSide(i) = "fallback";
        variantAlpha(i) = 0;
        variantBeta(i) = 0;
    end


    encoded = CartToSpherical_SPSO(path_i, []);
    particle(i).Position.r = encoded.r(1:nVar);
    particle(i).Position.psi = encoded.psi(1:nVar);
    particle(i).Position.phi = encoded.phi(1:nVar);
    particle(i).Position.r = min(max(particle(i).Position.r, VarMin.r), VarMax.r);
    particle(i).Position.psi = min(max(particle(i).Position.psi, VarMin.psi), VarMax.psi);
    particle(i).Position.phi = min(max(particle(i).Position.phi, VarMin.phi), VarMax.phi);

    particle(i).Velocity.r = VelMin.r + rand(VarSize) .* (VelMax.r - VelMin.r);
    particle(i).Velocity.psi = VelMin.psi + rand(VarSize) .* (VelMax.psi - VelMin.psi);
    particle(i).Velocity.phi = VelMin.phi + rand(VarSize) .* (VelMax.phi - VelMin.phi);

    particle(i).PathXYZ = positionToPathLocal(particle(i).Position, startAbs, endAbs, model, nVar);
    particle(i).Cost = pathCostByMyCostSPSOLocal(particle(i).PathXYZ, CostFunction, H);
    variantCost(i) = particle(i).Cost;

    if ~isfinite(particle(i).Cost)
        particle(i).PathXYZ = pathSeedXYZ;
        particle(i).Position = basePosition;
        particle(i).Cost = baseSeedCost;
        variantCost(i) = baseSeedCost;
        fallbackCount = fallbackCount + 1;
    end

    particle(i).Best.Position = particle(i).Position;
    particle(i).Best.Cost = particle(i).Cost;
    particle(i).Best.PathXYZ = particle(i).PathXYZ;

    if particle(i).Best.Cost < GlobalBest.Cost
        GlobalBest = particle(i).Best;
        initialBestIndex = i;
    end

end

uniquePathCount = countUniquePathsLocal({particle.PathXYZ});


BestCost = zeros(MaxIt, 1);


for it = 1:MaxIt
    BestCost(it) = GlobalBest.Cost;

    for i = 1:nPop
        particle(i).Velocity.r = w * particle(i).Velocity.r ...
            + c1 * rand(VarSize) .* (particle(i).Best.Position.r - particle(i).Position.r) ...
            + c2 * rand(VarSize) .* (GlobalBest.Position.r - particle(i).Position.r);
        particle(i).Velocity.r = max(particle(i).Velocity.r, VelMin.r);
        particle(i).Velocity.r = min(particle(i).Velocity.r, VelMax.r);
        particle(i).Position.r = particle(i).Position.r + particle(i).Velocity.r;
        outOfRange = particle(i).Position.r < VarMin.r | particle(i).Position.r > VarMax.r;
        particle(i).Velocity.r(outOfRange) = -particle(i).Velocity.r(outOfRange);
        particle(i).Position.r = max(particle(i).Position.r, VarMin.r);
        particle(i).Position.r = min(particle(i).Position.r, VarMax.r);

        particle(i).Velocity.psi = w * particle(i).Velocity.psi ...
            + c1 * rand(VarSize) .* (particle(i).Best.Position.psi - particle(i).Position.psi) ...
            + c2 * rand(VarSize) .* (GlobalBest.Position.psi - particle(i).Position.psi);
        particle(i).Velocity.psi = max(particle(i).Velocity.psi, VelMin.psi);
        particle(i).Velocity.psi = min(particle(i).Velocity.psi, VelMax.psi);
        particle(i).Position.psi = particle(i).Position.psi + particle(i).Velocity.psi;
        outOfRange = particle(i).Position.psi < VarMin.psi | particle(i).Position.psi > VarMax.psi;
        particle(i).Velocity.psi(outOfRange) = -particle(i).Velocity.psi(outOfRange);
        particle(i).Position.psi = max(particle(i).Position.psi, VarMin.psi);
        particle(i).Position.psi = min(particle(i).Position.psi, VarMax.psi);

        particle(i).Velocity.phi = w * particle(i).Velocity.phi ...
            + c1 * rand(VarSize) .* (particle(i).Best.Position.phi - particle(i).Position.phi) ...
            + c2 * rand(VarSize) .* (GlobalBest.Position.phi - particle(i).Position.phi);
        particle(i).Velocity.phi = max(particle(i).Velocity.phi, VelMin.phi);
        particle(i).Velocity.phi = min(particle(i).Velocity.phi, VelMax.phi);
        particle(i).Position.phi = particle(i).Position.phi + particle(i).Velocity.phi;
        outOfRange = particle(i).Position.phi < VarMin.phi | particle(i).Position.phi > VarMax.phi;
        particle(i).Velocity.phi(outOfRange) = -particle(i).Velocity.phi(outOfRange);
        particle(i).Position.phi = max(particle(i).Position.phi, VarMin.phi);
        particle(i).Position.phi = min(particle(i).Position.phi, VarMax.phi);

        particle(i).PathXYZ = positionToPathLocal(particle(i).Position, startAbs, endAbs, model, nVar);
        particle(i).Cost = pathCostByMyCostSPSOLocal(particle(i).PathXYZ, CostFunction, H);

        if particle(i).Cost < particle(i).Best.Cost
            particle(i).Best.Position = particle(i).Position;
            particle(i).Best.Cost = particle(i).Cost;
            particle(i).Best.PathXYZ = particle(i).PathXYZ;

            if particle(i).Best.Cost < GlobalBest.Cost
                GlobalBest = particle(i).Best;
            end
        end
    end

    w = w * wdamp;
end

BestPosition = GlobalBest.PathXYZ;
BestCostHistory = BestCost;
BestCost = GlobalBest.Cost;
zRel = xyzToRelativeZLocal(BestPosition, H);

spso = struct();
spso.best_sol = GlobalBest.Position;
spso.best_cost = BestCost;
spso.best_path_xyz = BestPosition;
spso.best_path_xy = BestPosition(:, 1:2);
spso.best_path_z_rel = zRel;
spso.BestCost = BestCost;
spso.BestCostHistory = BestCostHistory;
spso.initial_path_xyz = pathSeedXYZ;
spso.initial_cost = baseSeedCost;
spso.particle_count = nPop;
spso.MaxIt = MaxIt;
spso.GlobalBest = GlobalBest;
spso.cost_function = 'MyCost_SPSO';
spso.initial_population_cost = variantCost;
spso.initial_population_alpha = variantAlpha;
spso.initial_population_beta = variantBeta;
spso.initial_population_side = variantSide;
spso.initial_unique_path_count = uniquePathCount;
spso.initial_fallback_count = fallbackCount;
spso.initial_invalid_attempt_count = invalidAttemptCount;
spso.initial_global_best_index = initialBestIndex;

model = attachSPSOResultLocal(model, spso, BestPosition, zRel);


end

function pathXYZ = makeVariantPathLocal(basePath, H, model, alphaShift, betaShift, particleIndex, attempt)

pathXYZ = basePath;
nodeCount = size(pathXYZ, 1);
if nodeCount <= 2
    return;
end

noiseScale = 0.15 * abs(alphaShift) / max(1, attempt);
for j = 2:nodeCount-1
    tangent = basePath(j + 1, 1:2) - basePath(j - 1, 1:2);
    tangentNorm = norm(tangent);
    if tangentNorm < eps
        tangent = basePath(end, 1:2) - basePath(1, 1:2);
        tangentNorm = max(norm(tangent), eps);
    end

    normal = [-tangent(2), tangent(1)] / tangentNorm;
    phase = sin((particleIndex + j + attempt) * 1.618);
    xyNoise = noiseScale * phase * normal;
    pathXYZ(j, 1:2) = basePath(j, 1:2) + alphaShift * normal + xyNoise;
    pathXYZ(j, 1) = min(max(pathXYZ(j, 1), model.xmin), model.xmax);
    pathXYZ(j, 2) = min(max(pathXYZ(j, 2), model.ymin), model.ymax);

    groundZ = sampleGroundZLocal(pathXYZ(j, 1:2), H);
    pathXYZ(j, 3) = basePath(j, 3) + betaShift;
    pathXYZ(j, 3) = max(pathXYZ(j, 3), groundZ + model.zmin);
    pathXYZ(j, 3) = min(pathXYZ(j, 3), groundZ + model.zmax);
end

pathXYZ(1, :) = basePath(1, :);
pathXYZ(end, :) = basePath(end, :);

end

function pathXYZ = positionToPathLocal(position, startAbs, endAbs, model, nVar)

pathXYZ = zeros(nVar + 2, 3);
pathXYZ(1, :) = startAbs;
for s = 1:nVar
    pathXYZ(s + 1, 1) = pathXYZ(s, 1) + position.r(s) * cos(position.psi(s)) * sin(position.phi(s));
    pathXYZ(s + 1, 2) = pathXYZ(s, 2) + position.r(s) * cos(position.psi(s)) * cos(position.phi(s));
    pathXYZ(s + 1, 3) = pathXYZ(s, 3) + position.r(s) * sin(position.psi(s));
    pathXYZ(s + 1, 1) = min(max(pathXYZ(s + 1, 1), model.xmin), model.xmax);
    pathXYZ(s + 1, 2) = min(max(pathXYZ(s + 1, 2), model.ymin), model.ymax);
end
pathXYZ(end, :) = endAbs;

end

function cost = pathCostByMyCostSPSOLocal(pathXYZ, costFunction, H)

sol = struct();
sol.x = pathXYZ(2:end-1, 1)';
sol.y = pathXYZ(2:end-1, 2)';
sol.z = xyzToRelativeZLocal(pathXYZ(2:end-1, :), H)';
cost = costFunction(sol);

end

function valid = pathIsFiniteByMyCostOTPLocal(pathXYZ, H, model)

valid = true;
for e = 1:size(pathXYZ, 1)-1
    if ~isfinite(MyCost_OTP(pathXYZ(e, :), pathXYZ(e + 1, :), H, model))
        valid = false;
        return;
    end
end

end

function zRel = xyzToRelativeZLocal(pathXYZ, H)

zRel = zeros(size(pathXYZ, 1), 1);
for k = 1:size(pathXYZ, 1)
    zRel(k) = pathXYZ(k, 3) - sampleGroundZLocal(pathXYZ(k, 1:2), H);
end

end

function z = sampleGroundZLocal(pointXY, H)

xi = min(max(round(pointXY(1)), 1), size(H, 2));
yi = min(max(round(pointXY(2)), 1), size(H, 1));
z = H(yi, xi);

end

function count = countUniquePathsLocal(pathCell)

if isempty(pathCell)
    count = 0;
    return;
end

signature = strings(numel(pathCell), 1);
for i = 1:numel(pathCell)
    p = round(pathCell{i}, 4);
    signature(i) = join(string(p(:)'), ",");
end
count = numel(unique(signature));

end

function sideName = ternarySideLocal(side)

if side < 0
    sideName = "left";
else
    sideName = "right";
end

end

function model = attachSPSOResultLocal(model, spso, bestPosition, zRel)

model.spso = spso;
model.spso_path_xyz = bestPosition;
model.spso_path_xy = bestPosition(:, 1:2);
model.spso_path_z_rel = zRel;
model.best_position_spso = bestPosition;
model.best_path_xyz_spso = bestPosition;
model.best_path_xy_spso = bestPosition(:, 1:2);
model.best_path_z_rel_spso = zRel;

end
