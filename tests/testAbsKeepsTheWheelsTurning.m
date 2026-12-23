function testAbsKeepsTheWheelsTurning()
%TESTABSKEEPSTHEWHEELSTURNING Full braking locks the wheels without ABS. With ABS no axle slips past
%   40%, and the mean deceleration stays below what friction allows.
parameters = truck.defaultParameters();
controller = struct('rate_Hz', 100, 'memory', [], 'step', ...
    @(time, ~, ~, memory) deal(struct('steer', 0, 'brake', 1), memory, []));
with = truck.combination.simulate(parameters, controller, 2, 20);
parameters.combination.abs.enabled = false;
without = truck.combination.simulate(parameters, controller, 2, 20);
assert(max(without.wheelSlip(:)) > 0.95, 'the wheels should lock without ABS');
assert(max(with.wheelSlip(:)) < 0.4, 'a wheel slipped %.0f%% with ABS', ...
    100 * max(with.wheelSlip(:)));
assert(mean(with.deceleration) < parameters.tire.friction * parameters.gravity_mps2, ...
    'the truck brakes harder than friction allows');
end
