function study = combinationSwerveStudy(p)
%COMBINATIONSWERVESTUDY The tractor and semitrailer swerving around the stopped car, with the MPC and with
%   the preview driver at every preview time in p.swerve.previewSweep_s, at every distance.
w = p.swerve;
study.parameters = p;
study.distances_m = w.distanceSweep_m;
study.previews_s = w.previewSweep_s;
for d = 1:numel(w.distanceSweep_m)
    q = p;
    q.scenario.obstacleDistance_m = w.distanceSweep_m(d);
    run = truck.combination.simulate(q, truck.combination.mpcController(q), w.duration_s, q.scenario.speed_mps);
    study.mpc(d) = truck.combination.evaluate(run, q);
    study.mpcConverged(d) = all(cellfun(@(info) info.converged, run.info));
    study.mpcRuns{d} = shortRun(run);
    for k = 1:numel(w.previewSweep_s)
        run = truck.combination.simulate(q, truck.combination.previewDriver(q, w.previewSweep_s(k)), w.duration_s, q.scenario.speed_mps);
        study.driver(d, k) = truck.combination.evaluate(run, q);
    end
    fprintf('distance %d m: MPC %d, driver %s\n', w.distanceSweep_m(d), study.mpc(d).succeeded, mat2str([study.driver(d, :).succeeded]));
end
end

function short = shortRun(run)
rows = 1:5:numel(run.time);
short = struct('time', run.time(rows), 'pose', run.state(rows, 1:6), 'steer', run.state(rows, 15), 'axleLtr', run.axleLtr(rows, :), 'ltr', run.rearLtr(rows));
end
