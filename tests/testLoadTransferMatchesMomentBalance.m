function testLoadTransferMatchesMomentBalance()
%In a steady turn the load moved to the outside wheels balances the whole truck's roll moment about the
%ground: track * transfer = mass * ay * cgHeight + sprungMass * g * arm * roll, within 1%.
p = truck.defaultParameters();
q = truck.model.vehicleProperties(p);
speed = p.scenario.speed_mps;
angle = 1.5 * pi / 180;
controller = struct('rate_Hz', p.driver.rate_Hz, 'memory', [], 'step', @(~, ~, ~, memory) deal(angle, memory, []));
run = truck.sim.simulate(p, controller, 8, speed);
transferMoment = run.ltr(end) * sum(q.axleLoad) / 2 * q.track;
expected = q.mass * run.lateralAcceleration(end) * q.cgHeight + q.sprungMass * q.gravity * q.sprungArm * sin(run.roll(end));
assert(abs(transferMoment / expected - 1) < 0.01, 'transfer moment %.0f N m, expected %.0f N m', transferMoment, expected);
end
