function study = combinationSwerveStudy(parameters)
%COMBINATIONSWERVESTUDY The tractor and semitrailer swerving around the stopped car, with the MPC
%   and with the preview driver at every preview time in parameters.swerve.previewSweep_s, at every
%   distance.
swerve = parameters.swerve;
study.parameters = parameters;
study.distances_m = swerve.distanceSweep_m;
study.previews_s = swerve.previewSweep_s;
for distanceIndex = 1:numel(swerve.distanceSweep_m)
    properties = parameters;
    properties.scenario.obstacleDistance_m = swerve.distanceSweep_m(distanceIndex);
    run = truck.combination.simulate(properties, truck.combination.mpcController(properties), ...
        swerve.duration_s, properties.scenario.speed_mps);
    study.mpc(distanceIndex) = truck.combination.evaluate(run, properties);
    study.mpcConverged(distanceIndex) = all(cellfun(@(info) info.converged, run.info));
    study.mpcRuns{distanceIndex} = shortRun(run);
    for previewSweep_Index = 1:numel(swerve.previewSweep_s)
        run = truck.combination.simulate(properties, ...
            truck.combination.previewDriver(properties, ...
            swerve.previewSweep_s(previewSweep_Index)), swerve.duration_s, ...
            properties.scenario.speed_mps);
        study.driver(distanceIndex, previewSweep_Index) = truck.combination.evaluate(run, ...
            properties);
    end
    fprintf('distance %d m: MPC %d, driver %s\n', swerve.distanceSweep_m(distanceIndex), ...
        study.mpc(distanceIndex).succeeded, mat2str([study.driver(distanceIndex, :).succeeded]));
end
end

function short = shortRun(run)
rows = 1:5:numel(run.time);
short = struct('time', run.time(rows), 'pose', run.state(rows, 1:6), 'steer', ...
    run.state(rows, 15), 'axleLtr', run.axleLtr(rows, :), 'ltr', run.rearLtr(rows));
end
