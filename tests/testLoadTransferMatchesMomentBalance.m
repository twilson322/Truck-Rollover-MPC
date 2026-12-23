function testLoadTransferMatchesMomentBalance()
%In a steady turn the load moved to the outside wheels balances the whole truck's roll moment about
%the ground: track * transfer = mass * ay * cgHeight + sprungMass * g * arm * roll, within 1%.
parameters = truck.defaultParameters();
properties = truck.model.vehicleProperties(parameters);
speed = parameters.scenario.speed_mps;
angle = 1.5 * pi / 180;
controller = struct('rate_Hz', parameters.driver.rate_Hz, 'memory', [], 'step', ...
    @(~, ~, ~, memory) deal(angle, memory, []));
run = truck.sim.simulate(parameters, controller, 8, speed);
transferMoment = run.ltr(end) * sum(properties.axleLoad) / 2 * properties.track;
expected = properties.mass * run.lateralAcceleration(end) * properties.cgHeight + ...
    properties.sprungMass * properties.gravity * properties.sprungArm * sin(run.roll(end));
assert(abs(transferMoment / expected - 1) < 0.01, 'transfer moment %.0f N m, expected %.0f N m', ...
    transferMoment, expected);
end
