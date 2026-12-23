function study = thresholdStudy(parameters)
%THRESHOLDSTUDY Static rollover threshold: the truck drives a constant-speed turn whose steering
%   tightens slowly enough to stay in steady state, until every inner wheel lifts. The lateral
%   acceleration at that moment, in g, is compared with the rigid-vehicle estimate track / (2 *
%   cgHeight) and with that estimate corrected for the body's roll, which moves the center of mass
%   toward the outside of the turn.
properties = truck.model.vehicleProperties(parameters);
speed = parameters.threshold.speed_mps;
duration = parameters.steer.maxAngle_rad / parameters.threshold.steerRate_radps;
controller.rate_Hz = parameters.driver.rate_Hz;
controller.memory = [];
controller.step = @(time, ~, ~, memory) deal(parameters.threshold.steerRate_radps * time, ...
    memory, []);
run = truck.sim.simulate(parameters, controller, duration, speed);

model = truck.model.linearModel(speed, properties, parameters);
steady = -model.A(3:6, 3:6) \ model.A(3:6, 7);
rollPerLateralAcceleration = steady(3) / (model.lateralAcceleration(3:7) * [steady; 1]);
study.parameters = parameters;
study.run = run;
study.rigidEstimate_g = properties.track / (2 * properties.cgHeight);
study.rollGradient_radpg = rollPerLateralAcceleration * properties.gravity;
study.compliantEstimate_g = (properties.track / 2) / ...
    (properties.cgHeight + properties.sprungMass / properties.mass * properties.sprungArm * ...
    properties.gravity * rollPerLateralAcceleration);
study.measured_g = abs(run.lateralAcceleration(end)) / properties.gravity;
study.firstAxle = run.firstAxleLifted;
firstLift = find(run.time >= run.firstAxleLiftTime_s, 1);
study.firstAxleLift_g = abs(run.lateralAcceleration(firstLift)) / properties.gravity;
study.rollAtLift_rad = run.roll(end);
end
