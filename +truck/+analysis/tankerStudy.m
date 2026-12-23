function study = tankerStudy(p)
%TANKERSTUDY A round tank at several fill levels, with the liquid free to slosh and frozen in place.
%   For each it finds the largest steering step the truck takes without lifting its drive and trailer
%   axles' inner wheels, given as the sideways acceleration the step settles to in the linear model. It
%   then swerves with an MPC that models the slosh and with one that takes the load for solid.
t = p.tank;
speed = p.scenario.speed_mps;
p.scenario.obstacleDistance_m = t.obstacleDistance_m;
study.parameters = p;
study.fill = t.fillSweep;
for k = 1:numel(t.fillSweep)
    slosh = truck.combination.slosh(t.fillSweep(k), p);
    study.slosh(k) = slosh;
    liquid = truck.combination.tankerParameters(p, t.fillSweep(k), true);
    frozen = truck.combination.tankerParameters(p, t.fillSweep(k), false);
    study.stepLimit_g(k, :) = [largestStep(liquid, frozen, speed), largestStep(frozen, frozen, speed)];
    models = {liquid, frozen};
    for m = 1:2
        run = truck.combination.simulate(liquid, truck.combination.mpcController(liquid, models{m}), p.swerve.duration_s, speed);
        study.swerve(k, m) = truck.combination.evaluate(run, liquid);
        study.runs{k, m} = struct('time', run.time(1:5:end), 'pose', run.state(1:5:end, 1:7), 'ltr', run.rearLtr(1:5:end));
    end
    fprintf('fill %.1f: step limits %s g, swerve LTR %.2f with slosh modeled, %.2f without\n', t.fillSweep(k), mat2str(study.stepLimit_g(k, :), 3), study.swerve(k, 1).peakLtr, study.swerve(k, 2).peakLtr);
end
[study.stepLiquid, study.stepFrozen] = exampleSteps(p, speed);
end

function limit = largestStep(p, reference, speed)
% Bisects the sweep of step sizes for the last one that keeps the wheels down.
sweep = p.tank.stepSweep_g;
low = 0;
high = numel(sweep) + 1;
while high - low > 1
    middle = floor((low + high) / 2);
    run = stepRun(p, reference, sweep(middle), speed);
    if run.lifted
        high = middle;
    else
        low = middle;
    end
end
limit = sweep(max(low, 1));
end

function run = stepRun(p, reference, step_g, speed)
model = truck.combination.linearModel(speed, reference);
moving = ~ismember(model.states, {'Y', 'heading', 'steer'});
steady = -model.A(moving, moving) \ model.A(moving, strcmp(model.states, 'steer'));
names = model.states(moving);
steer = step_g * p.gravity_mps2 / speed / steady(strcmp(names, 'trailerYawRate'));
controller = struct('rate_Hz', 100, 'memory', [], 'step', @(time, ~, ~, memory) deal(struct('steer', steer * (time > 0.5), 'brake', 0), memory, []));
run = truck.combination.simulate(p, controller, p.tank.stepDuration_s, speed);
end

function [liquid, frozen] = exampleSteps(p, speed)
reference = truck.combination.tankerParameters(p, 0.5, false);
runs = {stepRun(truck.combination.tankerParameters(p, 0.5, true), reference, 0.3, speed), stepRun(reference, reference, 0.3, speed)};
for k = 1:2
    short{k} = struct('time', runs{k}.time(1:5:end), 'ltr', runs{k}.rearLtr(1:5:end), 'liquidAngle', runs{k}.state(1:5:end, 7)); %#ok<AGROW>
end
[liquid, frozen] = short{:};
end
