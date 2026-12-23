function testCombinationLinearModel()
%TESTCOMBINATIONLINEARMODEL For a small steering pulse, the MPC's linear model of the tractor and trailer
%   follows the full one within 5% of each signal's peak.
p = truck.defaultParameters();
speed = p.scenario.speed_mps;
steer = @(time) 0.003 * sin(pi * time) .* (time < 1);
controller = struct('rate_Hz', 500, 'memory', [], 'step', @(time, ~, ~, memory) deal(struct('steer', steer(time), 'brake', 0), memory, []));
run = truck.combination.simulate(p, controller, 3, speed);
model = truck.combination.linearModel(speed, p);
[Ad, Bd] = truck.model.discretize(model.A, model.B, 0.002);
x = zeros(size(Ad, 1), 1);
states = zeros(numel(run.time), numel(x));
for k = 1:numel(run.time)
    states(k, :) = x';
    for n = 1:5
        x = Ad * x + Bd * steer(run.time(k) + (n - 1) * 0.002);
    end
end
for name = {'tractorYawRate', 'trailerYawRate', 'trailerRoll'}
    column = strcmp(model.states, name{1});
    full = run.state(:, model.keep(column));
    difference = max(abs(states(:, column) - full)) / max(abs(full));
    assert(difference < 0.05, '%s differs by %.1f%%', name{1}, 100 * difference);
end
difference = max(abs(states * model.ltr' - run.rearLtr)) / max(abs(run.rearLtr));
assert(difference < 0.05, 'the load transfer differs by %.1f%%', 100 * difference);
end
