function study = swerveStudy(p)
%SWERVESTUDY The emergency swerve at p.scenario.speed_mps around a car stopped p.scenario.obstacleDistance_m
%   ahead. The preview driver runs once for every preview time in p.driver.previewSweep_s, and the MPC runs
%   once. For the MPC it also records how well the LTR computed from its own model states matches the
%   plant's, and the solver's effort per step. Then both are repeated with the car at every distance in
%   p.scenario.distanceSweep_m, recording which preview times clear the car, keep every wheel down and
%   stay on the road. The MPC's run at each distance is kept for the page's game, which replays it.
q = truck.model.vehicleProperties(p);
speed = p.scenario.speed_mps;
duration = p.scenario.duration_s;
sweep = p.driver.previewSweep_s;
study.parameters = p;
study.previewTime_s = sweep;
for k = numel(sweep):-1:1
    run = truck.sim.simulate(p, truck.control.previewDriver(p, sweep(k), speed), duration, speed);
    study.driver(k) = truck.sim.evaluate(run, p);
    study.driverRuns{k} = run;
end
run = truck.sim.simulate(p, truck.control.mpcController(p), duration, speed);
study.mpc = truck.sim.evaluate(run, p);
study.mpcRun = run;

model = truck.model.linearModel(speed, q, p);
modelStates = [run.Y, run.heading, run.lateralVelocity, run.yawRate, run.roll, nan(size(run.Y)), run.steer];
% Roll rate is not logged, so the comparison recomputes it from the logged roll angle.
modelStates(:, 6) = gradient(run.roll, run.time);
study.modelLtr = modelStates * model.ltr';
study.ltrError = study.modelLtr - run.ltr;
study.solveTime_s = cellfun(@(i) i.solveTime_s, run.info);
study.iterations = cellfun(@(i) i.iterations, run.info);
study.converged = cellfun(@(i) i.converged, run.info);
study.slack = cell2mat(cellfun(@(i) i.slack(:)', run.info, 'UniformOutput', false));
study.controlPeriod_s = 1 / p.mpc.rate_Hz;

distances = p.scenario.distanceSweep_m;
study.distance_m = distances;
study.driverSucceeds = false(numel(distances), numel(sweep));
study.mpcAtDistance = struct('peakLtr', {}, 'obstacleGap_m', {}, 'succeeds', {}, 'leftEdgeExcess_m', {}, 'wheelsLifted', {});
study.mpcRunAtDistance = cell(1, numel(distances));
for d = 1:numel(distances)
    q2 = p;
    q2.scenario.obstacleDistance_m = distances(d);
    for k = 1:numel(sweep)
        outcome = truck.sim.evaluate(truck.sim.simulate(q2, truck.control.previewDriver(q2, sweep(k), speed), duration, speed), q2);
        study.driverSucceeds(d, k) = succeeded(outcome);
    end
    run = truck.sim.simulate(q2, truck.control.mpcController(q2), duration, speed);
    outcome = truck.sim.evaluate(run, q2);
    study.mpcAtDistance(d) = struct('peakLtr', outcome.peakLtr, 'obstacleGap_m', outcome.obstacleGap_m, 'succeeds', succeeded(outcome), ...
        'leftEdgeExcess_m', outcome.leftEdgeExcess_m, 'wheelsLifted', outcome.wheelsLifted);
    study.mpcRunAtDistance{d} = run;
end
end

function ok = succeeded(outcome)
ok = ~outcome.wheelsLifted && outcome.reachedObstacle && ~outcome.hitObstacle && ~outcome.leftRoad;
end
