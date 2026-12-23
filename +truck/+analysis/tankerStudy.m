function study = tankerStudy(parameters)
%TANKERSTUDY A round tank at several fill levels, with the liquid free to slosh and frozen in place.
%   For each it finds the largest steering step the truck takes without lifting its drive and
%   trailer axles' inner wheels, given as the sideways acceleration the step settles to in the
%   linear model. It then swerves with an MPC that models the slosh and with one that takes the load
%   for solid.
tank = parameters.tank;
speed = parameters.scenario.speed_mps;
parameters.scenario.obstacleDistance_m = tank.obstacleDistance_m;
study.parameters = parameters;
study.fill = tank.fillSweep;
for caseIndex = 1:numel(tank.fillSweep)
    slosh = truck.combination.slosh(tank.fillSweep(caseIndex), parameters);
    study.slosh(caseIndex) = slosh;
    liquid = truck.combination.tankerParameters(parameters, tank.fillSweep(caseIndex), true);
    frozen = truck.combination.tankerParameters(parameters, tank.fillSweep(caseIndex), false);
    study.stepLimit_g(caseIndex, :) = [largestStep(liquid, frozen, speed), ...
        largestStep(frozen, frozen, speed)];
    models = {liquid, frozen};
    for modelIndex = 1:2
        run = truck.combination.simulate(liquid, ...
            truck.combination.mpcController(liquid, models{modelIndex}), ...
            parameters.swerve.duration_s, speed);
        study.swerve(caseIndex, modelIndex) = truck.combination.evaluate(run, liquid);
        study.runs{caseIndex, modelIndex} = struct('time', run.time(1:5:end), 'pose', ...
            run.state(1:5:end, 1:7), 'ltr', run.rearLtr(1:5:end));
    end
    fprintf('fill %.1f: step limits %s g, swerve LTR %.2f with slosh modeled, %.2f without\n', ...
        tank.fillSweep(caseIndex), mat2str(study.stepLimit_g(caseIndex, :), 3), ...
        study.swerve(caseIndex, 1).peakLtr, study.swerve(caseIndex, 2).peakLtr);
end
[study.stepLiquid, study.stepFrozen] = exampleSteps(parameters, speed);
end

function limit = largestStep(parameters, reference, speed)
% Bisects the sweep of step sizes for the last one that keeps the wheels down.
sweep = parameters.tank.stepSweep_g;
low = 0;
high = numel(sweep) + 1;
while high - low > 1
    middle = floor((low + high) / 2);
    run = stepRun(parameters, reference, sweep(middle), speed);
    if run.lifted
        high = middle;
    else
        low = middle;
    end
end
limit = sweep(max(low, 1));
end

function run = stepRun(parameters, reference, step_g, speed)
model = truck.combination.linearModel(speed, reference);
moving = ~ismember(model.states, {'Y', 'heading', 'steer'});
steady = -model.A(moving, moving) \ model.A(moving, strcmp(model.states, 'steer'));
names = model.states(moving);
steer = step_g * parameters.gravity_mps2 / speed / steady(strcmp(names, 'trailerYawRate'));
controller = struct('rate_Hz', 100, 'memory', [], 'step', ...
    @(time, ~, ~, memory) deal(struct('steer', steer * (time > 0.5), 'brake', 0), memory, []));
run = truck.combination.simulate(parameters, controller, parameters.tank.stepDuration_s, speed);
end

function [liquid, frozen] = exampleSteps(parameters, speed)
reference = truck.combination.tankerParameters(parameters, 0.5, false);
runs = {stepRun(truck.combination.tankerParameters(parameters, 0.5, true), reference, 0.3, ...
    speed), stepRun(reference, reference, 0.3, speed)};
for caseIndex = 1:2
    short{caseIndex} = struct('time', runs{caseIndex}.time(1:5:end), 'ltr', ... %#ok<AGROW>
        runs{caseIndex}.rearLtr(1:5:end), 'liquidAngle', runs{caseIndex}.state(1:5:end, 7));
end
[liquid, frozen] = short{:};
end
