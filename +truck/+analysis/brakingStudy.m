function study = brakingStudy(parameters)
%BRAKINGSTUDY Full braking from highway speed, straight and in a curve, on dry and wet road, with
%   and without ABS. It records the stopping distance and how far the trailer folds against the
%   tractor.
braking = parameters.braking;
frictions = [parameters.tire.friction, braking.wetFriction];
study.parameters = parameters;
study.frictions = frictions;
study.absOptions = [true, false];
for frictionIndex = 1:numel(frictions)
    for caseIndex = 1:2
        properties = parameters;
        properties.tire.friction = frictions(frictionIndex);
        properties.combination.abs.enabled = study.absOptions(caseIndex);
        study.straight(frictionIndex, caseIndex) = summarize(brakeRun(properties, 0), properties);
        study.curve(frictionIndex, caseIndex) = ...
            summarize(brakeRun(properties, braking.curveAcceleration_g(frictionIndex)), properties);
    end
end
end

function run = brakeRun(parameters, lateral_g)
% Steers gently into the curve, holds it, and brakes fully from brakeTime_s.
speed = parameters.braking.speed_mps;
steer = lateral_g * parameters.gravity_mps2 / speed / ...
    steadyYawRate(truck.combination.linearModel(speed, parameters));
brakeTime_s = 4;
controller = struct('rate_Hz', 100, 'memory', [], 'step', ...
    @(time, ~, ~, ...
    memory) deal(struct('steer', steer * min(1, time / 2), 'brake', ...
    double(time >= brakeTime_s)), memory, []));
run = truck.combination.simulate(parameters, controller, 40, speed);
run.brakeStart = find(run.time >= brakeTime_s, 1);
end

function ratio = steadyYawRate(model)
% Steady yaw rate per radian of steering, with the position and heading left out.
moving = ~ismember(model.states, {'Y', 'heading', 'steer'});
steady = -model.A(moving, moving) \ model.A(moving, strcmp(model.states, 'steer'));
names = model.states(moving);
ratio = steady(strcmp(names, 'tractorYawRate'));
end

function summary = summarize(run, parameters)
start = run.brakeStart;
path = [0; cumsum(hypot(diff(run.state(:, 1)), diff(run.state(:, 2))))];
summary.distance_m = path(end) - path(start);
summary.time_s = run.time(end) - run.time(start);
summary.jackknifed = run.jackknifed;
summary.lifted = run.lifted;
summary.peakArticulation_deg = max(abs(run.state(start:end, 4))) * 180 / pi;
summary.steadyArticulation_deg = abs(run.state(start, 4)) * 180 / pi;
summary.meanDeceleration_g = (run.state(start, 8) - run.state(end, 8)) / summary.time_s / ...
    parameters.gravity_mps2;
keep = 1:4:numel(run.time);
summary.time = run.time(keep);
summary.pose = run.state(keep, 1:4);
summary.speed = run.state(keep, 8);
summary.wheelSlip = run.wheelSlip(keep, :);
end
