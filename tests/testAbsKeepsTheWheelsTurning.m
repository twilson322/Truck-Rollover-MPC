function testAbsKeepsTheWheelsTurning()
%TESTABSKEEPSTHEWHEELSTURNING Full braking locks the wheels without ABS. With ABS no axle slips past 40%,
%   and the mean deceleration stays below what friction allows.
p = truck.defaultParameters();
controller = struct('rate_Hz', 100, 'memory', [], 'step', @(time, ~, ~, memory) deal(struct('steer', 0, 'brake', 1), memory, []));
with = truck.combination.simulate(p, controller, 2, 20);
p.combination.abs.enabled = false;
without = truck.combination.simulate(p, controller, 2, 20);
assert(max(without.wheelSlip(:)) > 0.95, 'the wheels should lock without ABS');
assert(max(with.wheelSlip(:)) < 0.4, 'a wheel slipped %.0f%% with ABS', 100 * max(with.wheelSlip(:)));
assert(mean(with.deceleration) < p.tire.friction * p.gravity_mps2, 'the truck brakes harder than friction allows');
end
