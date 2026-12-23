function testSteadyTurnMatchesLinearModel()
%At a small steering angle the nonlinear plant settles to the steady turn the MPC's linear model predicts,
%within 2% in yaw rate, roll angle and load transfer ratio.
p = truck.defaultParameters();
q = truck.model.vehicleProperties(p);
speed = p.scenario.speed_mps;
angle = 0.2 * pi / 180;
controller = struct('rate_Hz', p.driver.rate_Hz, 'memory', [], 'step', @(~, ~, ~, memory) deal(angle, memory, []));
run = truck.sim.simulate(p, controller, 6, speed);
model = truck.model.linearModel(speed, q, p);
steady = -model.A(3:6, 3:6) \ (model.A(3:6, 7) * angle);
predicted = [steady(2), steady(3), model.ltr * [0; 0; steady; angle]];
simulated = [run.yawRate(end), run.roll(end), run.ltr(end)];
assert(all(abs(simulated ./ predicted - 1) < 0.02), 'steady turn differs from the linear model: %s vs %s', mat2str(simulated, 4), mat2str(predicted, 4));
end
