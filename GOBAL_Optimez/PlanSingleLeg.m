function sol = PlanSingleLeg(model)
%PLANSINGLELEG Lap ke hoach mot chang: Dijkstra 2 chieu -> SPSO.

info = EvaluateThreatSimple(model);

sol = struct();
sol.info = info;
sol.spso = [];
sol.model = model;
sol.path_xyz = [];
sol.path_xy = [];
sol.path_z_rel = [];
sol.cost = inf;
sol.is_valid = false;
sol.mode = info.best_mode;

if ~logical(info.path_is_valid)
    fprintf('\n===== LAP KE HOACH MOT CHANG =====\n');
    fprintf('Dijkstra hop le    = 0\n');
    fprintf('che do             = %s\n', sol.mode);
    return;
end

[bestPathXYZ, bestCost, spso, modelOut] = SPSO_RUN(model, info);

sol.spso = spso;
sol.model = modelOut;
sol.path_xyz = double(bestPathXYZ);
sol.path_xy = sol.path_xyz(:, 1:2);
sol.cost = bestCost;
sol.is_valid = all(isfinite(sol.path_xyz(:))) && isfinite(bestCost);
sol.path_z_rel = spso.best_path_z_rel;

fprintf('\n===== LAP KE HOACH MOT CHANG =====\n');
fprintf('Dijkstra hop le    = %d\n', logical(info.path_is_valid));
fprintf('SPSO hop le        = %d\n', sol.is_valid);
fprintf('so node duong bay  = %d\n', size(sol.path_xyz, 1));
fprintf('chi phi sau SPSO   = %.6f\n', sol.cost);
fprintf('che do seed        = %s\n', sol.mode);

fprintf('so threat tren duong = %d\n', info.numThreat);
fprintf('so cum threat      = %d\n', info.numCluster);

end
