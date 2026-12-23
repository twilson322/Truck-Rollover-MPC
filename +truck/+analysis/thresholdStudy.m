function study = thresholdStudy(p)
%THRESHOLDSTUDY Static rollover threshold: the truck drives a constant-speed turn whose steering tightens
%   slowly enough to stay in steady state, until every inner wheel lifts. The lateral acceleration at that
%   moment, in g, is compared with the rigid-vehicle estimate track / (2 * cgHeight) and with that estimate
%   corrected for the body's roll, which moves the center of mass toward the outside of the turn.
q = truck.model.vehicleProperties(p);
speed = p.threshold.speed_mps;
duration = p.steer.maxAngle_rad / p.threshold.steerRate_radps;
controller.rate_Hz = p.driver.rate_Hz;
controller.memory = [];
controller.step = @(time, ~, ~, memory) deal(p.threshold.steerRate_radps * time, memory, []);
run = truck.sim.simulate(p, controller, duration, speed);

model = truck.model.linearModel(speed, q, p);
steady = -model.A(3:6, 3:6) \ model.A(3:6, 7);
rollPerLateralAcceleration = steady(3) / (model.lateralAcceleration(3:7) * [steady; 1]);
study.parameters = p;
study.run = run;
study.rigidEstimate_g = q.track / (2 * q.cgHeight);
study.rollGradient_radpg = rollPerLateralAcceleration * q.gravity;
study.compliantEstimate_g = (q.track / 2) / (q.cgHeight + q.sprungMass / q.mass * q.sprungArm * q.gravity * rollPerLateralAcceleration);
study.measured_g = abs(run.lateralAcceleration(end)) / q.gravity;
study.firstAxle = run.firstAxleLifted;
firstLift = find(run.time >= run.firstAxleLiftTime_s, 1);
study.firstAxleLift_g = abs(run.lateralAcceleration(firstLift)) / q.gravity;
study.rollAtLift_rad = run.roll(end);
end
