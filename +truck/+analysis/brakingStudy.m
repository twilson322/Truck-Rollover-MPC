function study = brakingStudy(p)
%BRAKINGSTUDY Full braking from highway speed, straight and in a curve, on dry and wet road, with and
%   without ABS. It records the stopping distance and how far the trailer folds against the tractor.
b = p.braking;
frictions = [p.tire.friction, b.wetFriction];
study.parameters = p;
study.frictions = frictions;
study.absOptions = [true, false];
for m = 1:numel(frictions)
    for k = 1:2
        q = p;
        q.tire.friction = frictions(m);
        q.combination.abs.enabled = study.absOptions(k);
        study.straight(m, k) = summarize(brakeRun(q, 0), q);
        study.curve(m, k) = summarize(brakeRun(q, b.curveAcceleration_g(m)), q);
    end
end
end

function run = brakeRun(p, lateral_g)
% Steers gently into the curve, holds it, and brakes fully from brakeTime_s.
speed = p.braking.speed_mps;
steer = lateral_g * p.gravity_mps2 / speed / steadyYawRate(truck.combination.linearModel(speed, p));
brakeTime_s = 4;
controller = struct('rate_Hz', 100, 'memory', [], 'step', @(time, ~, ~, memory) deal(struct('steer', steer * min(1, time / 2), 'brake', double(time >= brakeTime_s)), memory, []));
run = truck.combination.simulate(p, controller, 40, speed);
run.brakeStart = find(run.time >= brakeTime_s, 1);
end

function ratio = steadyYawRate(model)
% Steady yaw rate per radian of steering, with the position and heading left out.
moving = ~ismember(model.states, {'Y', 'heading', 'steer'});
steady = -model.A(moving, moving) \ model.A(moving, strcmp(model.states, 'steer'));
names = model.states(moving);
ratio = steady(strcmp(names, 'tractorYawRate'));
end

function s = summarize(run, p)
start = run.brakeStart;
path = [0; cumsum(hypot(diff(run.state(:, 1)), diff(run.state(:, 2))))];
s.distance_m = path(end) - path(start);
s.time_s = run.time(end) - run.time(start);
s.jackknifed = run.jackknifed;
s.lifted = run.lifted;
s.peakArticulation_deg = max(abs(run.state(start:end, 4))) * 180 / pi;
s.steadyArticulation_deg = abs(run.state(start, 4)) * 180 / pi;
s.meanDeceleration_g = (run.state(start, 8) - run.state(end, 8)) / s.time_s / p.gravity_mps2;
keep = 1:4:numel(run.time);
s.time = run.time(keep);
s.pose = run.state(keep, 1:4);
s.speed = run.state(keep, 8);
s.wheelSlip = run.wheelSlip(keep, :);
end
