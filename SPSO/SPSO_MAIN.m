function [spso, model] = SPSO_MAIN()
%SPSO_MAIN Random-initialized SPSO baseline for the MAP/SPSO model.
% The optimization loop follows the original SPSO_MAIN structure: create
% nPop random spherical solutions, update r/psi/phi velocities, then report
% the best SPSO path cost using MyCost_SPSO detail output.

clc;
close all;

%% Problem Definition

baseDir = fileparts(mfilename('fullpath'));
addpath(baseDir);

geojsonFiles = dir(fullfile(baseDir, '*.geojson'));
if isempty(geojsonFiles)
    error('SPSO_MAIN:NoGeoJSON', 'Khong tim thay file .geojson trong folder: %s', baseDir);
end

[~, idx] = max([geojsonFiles.bytes]);
overpassFile = fullfile(geojsonFiles(idx).folder, geojsonFiles(idx).name);
model = CreateModel_Overpass(overpassFile);

% Test points for the random SPSO baseline.
model.start = [200; 50; 10];
model.end = [400; 200; 10];

% Number of intermediate path nodes for random SPSO.
model.n = 10;

CostFunction = @(x) MyCost_SPSO(x, model);

nVar = model.n;
VarSize = [1 nVar];

VarMin.x = model.xmin;
VarMax.x = model.xmax;
VarMin.y = model.ymin;
VarMax.y = model.ymax;
VarMin.z = model.zmin;
VarMax.z = model.zmax;

VarMax.r = 2 * norm(model.start - model.end) / nVar;
VarMin.r = 0;

AngleRange = pi / 4;
VarMin.psi = -AngleRange;
VarMax.psi = AngleRange;

dirVector = model.end - model.start;
phi0 = atan2(dirVector(2), dirVector(1));
VarMin.phi = phi0 - AngleRange;
VarMax.phi = phi0 + AngleRange;

alpha = 0.5;
VelMax.r = alpha * (VarMax.r - VarMin.r);
VelMin.r = -VelMax.r;
VelMax.psi = alpha * (VarMax.psi - VarMin.psi);
VelMin.psi = -VelMax.psi;
VelMax.phi = alpha * (VarMax.phi - VarMin.phi);
VelMin.phi = -VelMax.phi;

%% PSO Parameters

MaxIt = 1000;
nPop = 2000;

w = 1;
wdamp = 0.4;
c1 = 1;
c2 = 1;

%% Initialization

empty_particle.Position = [];
empty_particle.Velocity = [];
empty_particle.Cost = [];
empty_particle.Best.Position = [];
empty_particle.Best.Cost = [];

GlobalBest.Cost = inf;
particle = repmat(empty_particle, nPop, 1);

isInit = false;
while ~isInit
    disp("Initialising...");

    for i = 1:nPop
        particle(i).Position = CreateRandomSolution_SPSO(VarSize, VarMin, VarMax);

        particle(i).Velocity.r = zeros(VarSize);
        particle(i).Velocity.psi = zeros(VarSize);
        particle(i).Velocity.phi = zeros(VarSize);

        particle(i).Cost = CostFunction(SphericalToCart_SPSO(particle(i).Position, model));

        particle(i).Best.Position = particle(i).Position;
        particle(i).Best.Cost = particle(i).Cost;

        if particle(i).Best.Cost < GlobalBest.Cost
            GlobalBest = particle(i).Best;
            isInit = true;
        end
    end
end

BestCost = zeros(MaxIt, 1);

%% PSO Main Loop

for it = 1:MaxIt
    BestCost(it) = GlobalBest.Cost;

    for i = 1:nPop
        particle(i).Velocity.r = w * particle(i).Velocity.r ...
            + c1 * rand(VarSize) .* (particle(i).Best.Position.r - particle(i).Position.r) ...
            + c2 * rand(VarSize) .* (GlobalBest.Position.r - particle(i).Position.r);
        particle(i).Velocity.r = max(particle(i).Velocity.r, VelMin.r);
        particle(i).Velocity.r = min(particle(i).Velocity.r, VelMax.r);
        particle(i).Position.r = particle(i).Position.r + particle(i).Velocity.r;
        OutOfTheRange = particle(i).Position.r < VarMin.r | particle(i).Position.r > VarMax.r;
        particle(i).Velocity.r(OutOfTheRange) = -particle(i).Velocity.r(OutOfTheRange);
        particle(i).Position.r = max(particle(i).Position.r, VarMin.r);
        particle(i).Position.r = min(particle(i).Position.r, VarMax.r);

        particle(i).Velocity.psi = w * particle(i).Velocity.psi ...
            + c1 * rand(VarSize) .* (particle(i).Best.Position.psi - particle(i).Position.psi) ...
            + c2 * rand(VarSize) .* (GlobalBest.Position.psi - particle(i).Position.psi);
        particle(i).Velocity.psi = max(particle(i).Velocity.psi, VelMin.psi);
        particle(i).Velocity.psi = min(particle(i).Velocity.psi, VelMax.psi);
        particle(i).Position.psi = particle(i).Position.psi + particle(i).Velocity.psi;
        OutOfTheRange = particle(i).Position.psi < VarMin.psi | particle(i).Position.psi > VarMax.psi;
        particle(i).Velocity.psi(OutOfTheRange) = -particle(i).Velocity.psi(OutOfTheRange);
        particle(i).Position.psi = max(particle(i).Position.psi, VarMin.psi);
        particle(i).Position.psi = min(particle(i).Position.psi, VarMax.psi);

        particle(i).Velocity.phi = w * particle(i).Velocity.phi ...
            + c1 * rand(VarSize) .* (particle(i).Best.Position.phi - particle(i).Position.phi) ...
            + c2 * rand(VarSize) .* (GlobalBest.Position.phi - particle(i).Position.phi);
        particle(i).Velocity.phi = max(particle(i).Velocity.phi, VelMin.phi);
        particle(i).Velocity.phi = min(particle(i).Velocity.phi, VelMax.phi);
        particle(i).Position.phi = particle(i).Position.phi + particle(i).Velocity.phi;
        OutOfTheRange = particle(i).Position.phi < VarMin.phi | particle(i).Position.phi > VarMax.phi;
        particle(i).Velocity.phi(OutOfTheRange) = -particle(i).Velocity.phi(OutOfTheRange);
        particle(i).Position.phi = max(particle(i).Position.phi, VarMin.phi);
        particle(i).Position.phi = min(particle(i).Position.phi, VarMax.phi);

        particle(i).Cost = CostFunction(SphericalToCart_SPSO(particle(i).Position, model));

        if particle(i).Cost < particle(i).Best.Cost
            particle(i).Best.Position = particle(i).Position;
            particle(i).Best.Cost = particle(i).Cost;

            if particle(i).Best.Cost < GlobalBest.Cost
                GlobalBest = particle(i).Best;
            end
        end
    end

    w = w * wdamp;
    disp(['Iteration ' num2str(it) ': Best Cost = ' num2str(BestCost(it))]);
end

%% Output

BestPosition = SphericalToCart_SPSO(GlobalBest.Position, model);
[BestCostFinal, costDetail] = MyCost_SPSO(BestPosition, model);

spso = struct();
spso.mode = 'random_initialization';
spso.best_sol = GlobalBest.Position;
spso.best_position = BestPosition;
spso.best_path_xyz = [model.start(:)'; BestPosition.x(:), BestPosition.y(:), BestPosition.z(:); model.end(:)'];
spso.best_cost = BestCostFinal;
spso.cost_detail = costDetail;
spso.BestCost = BestCost;
spso.BestCostHistory = BestCost;
spso.MaxIt = MaxIt;
spso.nPop = nPop;
spso.w0 = 1;
spso.wdamp = wdamp;
spso.c1 = c1;
spso.c2 = c2;
spso.alpha = alpha;
spso.AngleRange = AngleRange;

model.spso_random = spso;

printSPSOCostTable(spso);
plotSPSOConvergence(spso);
showSPSOCostTableFigure(spso);

end

% =========================================================================
function printSPSOCostTable(spso)

d = spso.cost_detail;

Algorithm = "SPSO";
NodeCount = size(spso.best_path_xyz, 1);
EdgeCount = max(0, NodeCount - 1);
J1_Length = d.J1_length;
J2_Safety = d.J2_safety;
J3_Altitude = d.J3_altitude;
J4_Smooth = d.J4_smooth;
TotalCost = d.total_cost;
IsFinite = d.is_finite;

costTable = table(Algorithm, NodeCount, EdgeCount, J1_Length, J2_Safety, ...
    J3_Altitude, J4_Smooth, TotalCost, IsFinite);

fprintf('\n================ BANG CHI PHI SPSO ================\n');
disp(costTable);
fprintf('====================================================\n');

end

% =========================================================================
function plotSPSOConvergence(spso)

bestCost = spso.BestCostHistory(:);
bestCost = bestCost(isfinite(bestCost));

if isempty(bestCost)
    return;
end

figure('Name', 'BIểu đồ hội tự của SPSO gốc', ...
    'Units', 'normalized', ...
    'OuterPosition', [0.30 0.18 0.42 0.52]);
plot(bestCost, 'LineWidth', 2);
xlabel('Số vòng cải tạo');
ylabel('Chi phí tốt nhất');
title('Biểu đồ hội tụ của SPSO gốc');
grid on;
box on;

end

% =========================================================================
function showSPSOCostTableFigure(spso)

d = spso.cost_detail;

Algorithm = "SPSO";
NodeCount = size(spso.best_path_xyz, 1);
EdgeCount = max(0, NodeCount - 1);
J1_Length = d.J1_length;
J2_Safety = d.J2_safety;
J3_Altitude = d.J3_altitude;
J4_Smooth = d.J4_smooth;
TotalCost = d.total_cost;
IsFinite = d.is_finite;

costTable = table(Algorithm, NodeCount, EdgeCount, J1_Length, J2_Safety, ...
    J3_Altitude, J4_Smooth, TotalCost, IsFinite);

fig = figure(6);
clf(fig);
set(fig, 'Name', 'Figure 1 - Bẳng chi phí SPSO', ...
    'NumberTitle', 'off', ...
    'Units', 'normalized', ...
    'OuterPosition', [0.20 0.22 0.60 0.34]);

uicontrol(fig, 'Style', 'text', ...
    'Units', 'normalized', ...
    'Position', [0.03 0.86 0.94 0.09], ...
    'String', 'Bẳng chi phí SPSO', ...
    'FontWeight', 'bold', ...
    'FontSize', 13, ...
    'HorizontalAlignment', 'center');

tableData = [cellstr(costTable.Algorithm), ...
    num2cell(costTable.NodeCount), ...
    num2cell(costTable.EdgeCount), ...
    num2cell(costTable.J1_Length), ...
    num2cell(costTable.J2_Safety), ...
    num2cell(costTable.J3_Altitude), ...
    num2cell(costTable.J4_Smooth), ...
    num2cell(costTable.TotalCost), ...
    num2cell(costTable.IsFinite)];

uitable(fig, ...
    'Data', tableData, ...
    'ColumnName', costTable.Properties.VariableNames, ...
    'Units', 'normalized', ...
    'Position', [0.03 0.13 0.94 0.68], ...
    'ColumnWidth', {90, 80, 80, 95, 95, 105, 95, 95, 80}, ...
    'FontSize', 10);

uicontrol(fig, 'Style', 'text', ...
    'Units', 'normalized', ...
    'Position', [0.03 0.04 0.94 0.05], ...
    'String', 'Ghi chú: Bảng so của SPSO gốc', ...
    'FontSize', 9, ...
    'HorizontalAlignment', 'left');

end
