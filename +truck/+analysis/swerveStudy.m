function study = swerveStudy(parameters)
%SWERVESTUDY The emergency swerve at parameters.scenario.speed_mps around a car stopped
%   parameters.scenario.obstacleDistance_m ahead. The preview driver runs once for every preview
%   time in parameters.driver.previewSweep_s, and the MPC runs once. For the MPC it also records how
%   well the LTR computed from its own model states matches the plant's, and the solver's effort per
%   step. Then both are repeated with the car at every distance in
%   parameters.scenario.distanceSweep_m, recording which preview times clear the car, keep every
%   wheel down and stay on the road. The MPC's run at each distance is kept for the page's game,
%   which replays it.
properties = truck.model.vehicleProperties(parameters);
speed = parameters.scenario.speed_mps;
duration = parameters.scenario.duration_s;
sweep = parameters.driver.previewSweep_s;
study.parameters = parameters;
study.previewTime_s = sweep;
for speedIndex = numel(sweep):-1:1
    run = truck.sim.simulate(parameters, ...
        truck.control.previewDriver(parameters, sweep(speedIndex), speed), duration, speed);
    study.driver(speedIndex) = truck.sim.evaluate(run, parameters);
    study.driverRuns{speedIndex} = run;
end
run = truck.sim.simulate(parameters, truck.control.mpcController(parameters), duration, speed);
study.mpc = truck.sim.evaluate(run, parameters);
study.mpcRun = run;

model = truck.model.linearModel(speed, properties, parameters);
modelStates = [run.Y, run.heading, run.lateralVelocity, run.yawRate, run.roll, nan(size(run.Y)), ...
    run.steer];
% Roll rate is not logged, so the comparison recomputes it from the logged roll angle.
modelStates(:, 6) = gradient(run.roll, run.time);
study.modelLtr = modelStates * model.ltr';
study.ltrError = study.modelLtr - run.ltr;
study.solveTime_s = cellfun(@(info) info.solveTime_s, run.info);
study.iterations = cellfun(@(info) info.iterations, run.info);
study.converged = cellfun(@(info) info.converged, run.info);
study.slack = cell2mat(cellfun(@(info) info.slack(:)', run.info, 'UniformOutput', false));
study.controlPeriod_s = 1 / parameters.mpc.rate_Hz;

distances = parameters.scenario.distanceSweep_m;
study.distance_m = distances;
study.driverSucceeds = false(numel(distances), numel(sweep));
study.mpcAtDistance = struct('peakLtr', {}, 'obstacleGap_m', {}, 'succeeds', {}, ...
    'leftEdgeExcess_m', {}, 'wheelsLifted', {});
study.mpcRunAtDistance = cell(1, numel(distances));
for distanceIndex = 1:numel(distances)
    variant = parameters;
    variant.scenario.obstacleDistance_m = distances(distanceIndex);
    for speedIndex = 1:numel(sweep)
        outcome = truck.sim.evaluate(truck.sim.simulate(variant, ...
            truck.control.previewDriver(variant, sweep(speedIndex), speed), duration, speed), ...
            variant);
        study.driverSucceeds(distanceIndex, speedIndex) = succeeded(outcome);
    end
    run = truck.sim.simulate(variant, truck.control.mpcController(variant), duration, speed);
    outcome = truck.sim.evaluate(run, variant);
    study.mpcAtDistance(distanceIndex) = struct('peakLtr', outcome.peakLtr, 'obstacleGap_m', ...
        outcome.obstacleGap_m, 'succeeds', succeeded(outcome), ...
        'leftEdgeExcess_m', outcome.leftEdgeExcess_m, 'wheelsLifted', outcome.wheelsLifted);
    study.mpcRunAtDistance{distanceIndex} = run;
end
end

function success = succeeded(outcome)
success = ~outcome.wheelsLifted && outcome.reachedObstacle && ~outcome.hitObstacle && ...
    ~outcome.leftRoad;
end
