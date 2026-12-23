function study = loadHeightStudy(parameters)
%LOADHEIGHTSTUDY What the MPC loses when the load is higher than it was told, and what the estimator
%   wins back. For each true load height the truck first drives
%   parameters.loadHeight.wanderDuration_s with gentle steering, from which the height is estimated.
%   It then swerves with an MPC that believes the nominal height, one that uses the estimate and one
%   that knows the truth.
loadHeight = parameters.loadHeight;
speed = parameters.scenario.speed_mps;
parameters.scenario.obstacleDistance_m = loadHeight.obstacleDistance_m;
study.parameters = parameters;
study.trueHeight_m = loadHeight.sweep_m;
for sweepIndex = 1:numel(loadHeight.sweep_m)
    actual = truck.combination.withLoadHeight(parameters, loadHeight.sweep_m(sweepIndex));
    [estimate, history] = wander(actual, parameters, speed, sweepIndex);
    study.estimate_m(sweepIndex) = estimate;
    study.history(:, sweepIndex) = history;
    beliefs = [loadHeight.believed_m, estimate, loadHeight.sweep_m(sweepIndex)];
    for beliefIndex = 1:numel(beliefs)
        controller = truck.combination.mpcController(actual, ...
            truck.combination.withLoadHeight(parameters, beliefs(beliefIndex)));
        run = truck.combination.simulate(actual, controller, parameters.swerve.duration_s, speed);
        result = truck.combination.evaluate(run, actual);
        study.peakLtr(sweepIndex, beliefIndex) = result.peakLtr;
        study.succeeded(sweepIndex, beliefIndex) = result.succeeded;
        study.lifted(sweepIndex, beliefIndex) = result.lifted;
        study.obstacleSpace_m(sweepIndex, beliefIndex) = result.obstacleSpace_m;
        study.runs{sweepIndex, beliefIndex} = struct('time', run.time(1:5:end), 'pose', ...
            run.state(1:5:end, 1:6), 'ltr', run.rearLtr(1:5:end));
    end
    fprintf('load height %.1f m: estimate %.2f m, peak LTR %s\n', ...
        loadHeight.sweep_m(sweepIndex), estimate, mat2str(study.peakLtr(sweepIndex, :), 3));
end
study.beliefs = {'nominal', 'estimate', 'truth'};
end

function [height_m, history] = wander(actual, believed, speed, seed)
loadHeight = believed.loadHeight;
controller = struct('rate_Hz', loadHeight.sampleRate_Hz, 'memory', [], 'step', ...
    @(time, ~, ~, memory) deal(struct('steer', ...
        loadHeight.wander_rad * sin(2 * pi * time / loadHeight.wanderPeriod_s), 'brake', 0), ...
        memory, []));
run = truck.combination.simulate(actual, controller, loadHeight.wanderDuration_s, speed);
every = round(believed.sim.log_Hz / loadHeight.sampleRate_Hz);
rows = 1:every:numel(run.time);
randn('state', seed); %#ok<RAND>
noise = @(size, deviation) deviation * randn(size);
sensors.time = run.time(rows);
sensors.roll = run.state(rows, 5:6) + noise([numel(rows), 2], loadHeight.rollNoise_rad);
sensors.rollRate = run.state(rows, 12:13) + noise([numel(rows), 2], loadHeight.rollRateNoise_radps);
sensors.acceleration = run.trailerLateralAcceleration(rows) + ...
    noise([numel(rows), 1], loadHeight.accelerationNoise_mps2);
[height_m, history] = truck.combination.estimateLoadHeight(sensors, believed);
end
