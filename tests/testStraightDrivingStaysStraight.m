function testStraightDrivingStaysStraight()
%With the steering centered, the truck keeps driving straight with no yaw, roll or load transfer.
p = truck.defaultParameters();
controller = struct('rate_Hz', p.driver.rate_Hz, 'memory', [], 'step', @(~, ~, ~, memory) deal(0, memory, []));
run = truck.sim.simulate(p, controller, 1, p.scenario.speed_mps);
assert(max(abs([run.Y; run.heading; run.yawRate; run.roll; run.ltr])) < 1e-12, 'the truck drifted with centered steering');
assert(abs(run.X(end) - p.scenario.speed_mps * run.time(end)) < 1e-9, 'distance traveled is wrong');
end
