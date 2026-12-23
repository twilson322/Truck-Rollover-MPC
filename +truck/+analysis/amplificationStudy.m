function study = amplificationStudy(p)
%AMPLIFICATIONSTUDY Rearward amplification: how much harder the trailer is thrown sideways than the
%   tractor's steer axle in one lane-change steering cycle (SAE J2179). The steering amplitude is scaled
%   until the steer axle's peak acceleration is p.amplification.lateralAcceleration_g. It is repeated over
%   steering periods and over speeds.
a = p.amplification;
study.parameters = p;
[study.ratio, study.run] = amplification(p, a.speed_mps, a.period_s);
study.periods_s = a.periodSweep_s;
study.ratioByPeriod = arrayfun(@(period) amplification(p, a.speed_mps, period), a.periodSweep_s);
study.speeds_mps = a.speedSweep_mps;
study.ratioBySpeed = arrayfun(@(speed) amplification(p, speed, a.period_s), a.speedSweep_mps);
end

function [ratio, run] = amplification(p, speed, period)
a = p.amplification;
amplitude = 0.02;
controller = struct('rate_Hz', 100, 'memory', []);
for pass = 1:3
    controller.step = @(time, ~, ~, memory) deal(struct('steer', amplitude * (time < period) * sin(2 * pi * time / period), 'brake', 0), memory, []);
    run = truck.combination.simulate(p, controller, period + 3, speed);
    amplitude = amplitude * a.lateralAcceleration_g * p.gravity_mps2 / max(abs(run.steerAxleLateralAcceleration));
end
ratio = max(abs(run.trailerLateralAcceleration)) / max(abs(run.steerAxleLateralAcceleration));
end
