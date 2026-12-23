function study = amplificationStudy(parameters)
%AMPLIFICATIONSTUDY Rearward amplification: how much harder the trailer is thrown sideways than the
%   tractor's steer axle in one lane-change steering cycle (SAE J2179). The steering amplitude is
%   scaled until the steer axle's peak acceleration is
%   parameters.amplification.lateralAcceleration_g. It is repeated over steering periods and over
%   speeds.
amplificationParameters = parameters.amplification;
study.parameters = parameters;
[study.ratio, study.run] = amplification(parameters, amplificationParameters.speed_mps, ...
    amplificationParameters.period_s);
study.periods_s = amplificationParameters.periodSweep_s;
study.ratioByPeriod = arrayfun(@(period) amplification(parameters, ...
    amplificationParameters.speed_mps, period), amplificationParameters.periodSweep_s);
study.speeds_mps = amplificationParameters.speedSweep_mps;
study.ratioBySpeed = arrayfun(@(speed) amplification(parameters, speed, ...
    amplificationParameters.period_s), amplificationParameters.speedSweep_mps);
end

function [ratio, run] = amplification(parameters, speed, period)
amplificationParameters = parameters.amplification;
amplitude = 0.02;
controller = struct('rate_Hz', 100, 'memory', []);
for pass = 1:3
    controller.step = @(time, ~, ~, ...
        memory) deal(struct('steer', amplitude * (time < period) * sin(2 * pi * time / period), ...
        'brake', 0), memory, []);
    run = truck.combination.simulate(parameters, controller, period + 3, speed);
    amplitude = amplitude * amplificationParameters.lateralAcceleration_g * ...
        parameters.gravity_mps2 / max(abs(run.steerAxleLateralAcceleration));
end
ratio = max(abs(run.trailerLateralAcceleration)) / max(abs(run.steerAxleLateralAcceleration));
end
