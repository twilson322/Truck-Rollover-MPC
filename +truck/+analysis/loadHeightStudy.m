function study = loadHeightStudy(p)
%LOADHEIGHTSTUDY What the MPC loses when the load is higher than it was told, and what the estimator wins back.
%   For each true load height the truck first drives p.loadHeight.wanderDuration_s with gentle steering,
%   from which the height is estimated. It then swerves with an MPC that believes the nominal height, one
%   that uses the estimate and one that knows the truth.
h = p.loadHeight;
speed = p.scenario.speed_mps;
p.scenario.obstacleDistance_m = h.obstacleDistance_m;
study.parameters = p;
study.trueHeight_m = h.sweep_m;
for k = 1:numel(h.sweep_m)
    actual = truck.combination.withLoadHeight(p, h.sweep_m(k));
    [estimate, history] = wander(actual, p, speed, k);
    study.estimate_m(k) = estimate;
    study.history(:, k) = history;
    beliefs = [h.believed_m, estimate, h.sweep_m(k)];
    for b = 1:numel(beliefs)
        controller = truck.combination.mpcController(actual, truck.combination.withLoadHeight(p, beliefs(b)));
        run = truck.combination.simulate(actual, controller, p.swerve.duration_s, speed);
        result = truck.combination.evaluate(run, actual);
        study.peakLtr(k, b) = result.peakLtr;
        study.succeeded(k, b) = result.succeeded;
        study.lifted(k, b) = result.lifted;
        study.obstacleSpace_m(k, b) = result.obstacleSpace_m;
        study.runs{k, b} = struct('time', run.time(1:5:end), 'pose', run.state(1:5:end, 1:6), 'ltr', run.rearLtr(1:5:end));
    end
    fprintf('load height %.1f m: estimate %.2f m, peak LTR %s\n', h.sweep_m(k), estimate, mat2str(study.peakLtr(k, :), 3));
end
study.beliefs = {'nominal', 'estimate', 'truth'};
end

function [height_m, history] = wander(actual, believed, speed, seed)
h = believed.loadHeight;
controller = struct('rate_Hz', h.sampleRate_Hz, 'memory', [], 'step', ...
    @(time, ~, ~, memory) deal(struct('steer', h.wander_rad * sin(2 * pi * time / h.wanderPeriod_s), 'brake', 0), memory, []));
run = truck.combination.simulate(actual, controller, h.wanderDuration_s, speed);
every = round(believed.sim.log_Hz / h.sampleRate_Hz);
rows = 1:every:numel(run.time);
randn('state', seed); %#ok<RAND>
noise = @(size, sd) sd * randn(size);
sensors.time = run.time(rows);
sensors.roll = run.state(rows, 5:6) + noise([numel(rows), 2], h.rollNoise_rad);
sensors.rollRate = run.state(rows, 12:13) + noise([numel(rows), 2], h.rollRateNoise_radps);
sensors.acceleration = run.trailerLateralAcceleration(rows) + noise([numel(rows), 1], h.accelerationNoise_mps2);
[height_m, history] = truck.combination.estimateLoadHeight(sensors, believed);
end
