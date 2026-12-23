function validateParameters(p)
%VALIDATEPARAMETERS Stops with an error that names the parameter when a value is out of range.
t = p.truck;
requirePositive(p.gravity_mps2, 'gravity_mps2');
requirePositive(t.sprungMass_kg, 'truck.sprungMass_kg');
requirePositiveVector(t.unsprungMass_kg, 'truck.unsprungMass_kg');
requirePositive(t.cgToFrontAxle_m, 'truck.cgToFrontAxle_m');
requirePositive(t.cgToRearAxle_m, 'truck.cgToRearAxle_m');
requirePositive(t.trackWidth_m, 'truck.trackWidth_m');
require(t.sprungCgHeight_m > max(t.rollCenterHeight_m), 'truck.sprungCgHeight_m must be above both roll centers');
require(all(t.rollCenterHeight_m >= 0), 'truck.rollCenterHeight_m must not be negative');
requirePositiveVector(t.rollStiffness_Nmprad, 'truck.rollStiffness_Nmprad');
requirePositiveVector(t.rollDamping_Nmsprad, 'truck.rollDamping_Nmsprad');
q = truck.model.vehicleProperties(p);
require(sum(t.rollStiffness_Nmprad) > t.sprungMass_kg * p.gravity_mps2 * q.sprungArm, ...
    'truck.rollStiffness_Nmprad is too low: the body would fall over under its own weight');
requirePositive(t.bodyWidth_m, 'truck.bodyWidth_m');
requirePositiveVector(p.tire.loadStiffness_prad, 'tire.loadStiffness_prad');
require(p.tire.friction > 0 && p.tire.friction <= 1.5, 'tire.friction must be between 0 and 1.5');
require(p.tire.shapeFactor > 1 && p.tire.shapeFactor < 2, 'tire.shapeFactor must be between 1 and 2');
require(p.tire.curvatureFactor < 1, 'tire.curvatureFactor must be below 1');
requirePositive(p.tire.relaxationLength_m, 'tire.relaxationLength_m');
requirePositive(p.steer.maxAngle_rad, 'steer.maxAngle_rad');
requirePositive(p.steer.maxRate_radps, 'steer.maxRate_radps');
requirePositive(p.steer.lag_s, 'steer.lag_s');
requirePositive(p.sim.step_s, 'sim.step_s');
require(isWholeNumber(1 / (p.sim.log_Hz * p.sim.step_s)), 'sim.log_Hz must divide 1 / sim.step_s');
require(isWholeNumber(1 / (p.mpc.rate_Hz * p.sim.step_s)), 'mpc.rate_Hz must divide 1 / sim.step_s');
require(isWholeNumber(1 / (p.driver.rate_Hz * p.sim.step_s)), 'driver.rate_Hz must divide 1 / sim.step_s');
requirePositive(p.scenario.speed_mps, 'scenario.speed_mps');
requirePositive(p.scenario.obstacleDistance_m, 'scenario.obstacleDistance_m');
require(p.scenario.obstacleWidth_m < p.road.laneWidth_m, 'scenario.obstacleWidth_m must be narrower than the lane');
require(p.mpc.ltrLimit > 0 && p.mpc.ltrLimit < 1, 'mpc.ltrLimit must be between 0 and 1');
requirePositive(p.mpc.slipLimit_rad, 'mpc.slipLimit_rad');
require(isWholeNumber(p.mpc.horizonSteps) && p.mpc.horizonSteps >= 2, 'mpc.horizonSteps must be a whole number of at least 2');
require(p.mpc.horizonSteps / p.mpc.rate_Hz * p.scenario.speed_mps > p.scenario.obstacleDistance_m + q.halfLength(1), ...
    'mpc.horizonSteps is too short to see past the stopped car at the start');
requirePositive(p.driver.previewTime_s, 'driver.previewTime_s');
require(p.driver.reactionDelay_s >= 0, 'driver.reactionDelay_s must not be negative');
requirePositive(p.threshold.steerRate_radps, 'threshold.steerRate_radps');
end

function require(condition, message)
if ~condition
    error('truck:invalidParameter', '%s', message);
end
end

function requirePositive(value, name)
require(isscalar(value) && isfinite(value) && value > 0, sprintf('%s must be a positive number', name));
end

function requirePositiveVector(value, name)
require(numel(value) == 2 && all(isfinite(value)) && all(value > 0), sprintf('%s must be two positive numbers, [front, rear]', name));
end

function result = isWholeNumber(value)
result = abs(value - round(value)) < 1e-9;
end
