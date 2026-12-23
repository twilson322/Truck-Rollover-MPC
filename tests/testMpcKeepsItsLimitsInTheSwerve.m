function testMpcKeepsItsLimitsInTheSwerve()
%In the default 90 km/h swerve the MPC's commands stay inside the steering limits, its solver converges
%every step, and the truck keeps every wheel down, stays on the road and passes the stopped car with the
%requested clearance.
p = truck.defaultParameters();
run = truck.sim.simulate(p, truck.control.mpcController(p), p.scenario.duration_s, p.scenario.speed_mps);
result = truck.sim.evaluate(run, p);
assert(all(cellfun(@(i) i.converged, run.info)), 'the QP solver did not converge every step');
assert(max(abs(run.steerCommand)) <= p.steer.maxAngle_rad + 1e-9, 'steering command beyond its limit');
assert(~result.wheelsLifted && result.peakLtr < p.mpc.ltrLimit, 'peak LTR %.3f above the limit', result.peakLtr);
assert(~result.leftRoad, 'the truck left the road');
assert(result.obstacleGap_m >= p.scenario.clearance_m - 0.05, 'gap to the stopped car %.2f m', result.obstacleGap_m);
end
