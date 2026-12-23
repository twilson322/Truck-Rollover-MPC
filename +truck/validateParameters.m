function validateParameters(parameters)
%VALIDATEPARAMETERS Stops with an error that names the parameter when a value is out of range.
truckParameters = parameters.truck;
requirePositive(parameters.gravity_mps2, 'gravity_mps2');
requirePositive(truckParameters.sprungMass_kg, 'truck.sprungMass_kg');
requirePositiveVector(truckParameters.unsprungMass_kg, 'truck.unsprungMass_kg');
requirePositive(truckParameters.cgToFrontAxle_m, 'truck.cgToFrontAxle_m');
requirePositive(truckParameters.cgToRearAxle_m, 'truck.cgToRearAxle_m');
requirePositive(truckParameters.trackWidth_m, 'truck.trackWidth_m');
require(truckParameters.sprungCgHeight_m > max(truckParameters.rollCenterHeight_m), ...
    'truck.sprungCgHeight_m must be above both roll centers');
require(all(truckParameters.rollCenterHeight_m >= 0), ...
    'truck.rollCenterHeight_m must not be negative');
requirePositiveVector(truckParameters.rollStiffness_Nmprad, 'truck.rollStiffness_Nmprad');
requirePositiveVector(truckParameters.rollDamping_Nmsprad, 'truck.rollDamping_Nmsprad');
properties = truck.model.vehicleProperties(parameters);
require(sum(truckParameters.rollStiffness_Nmprad) > truckParameters.sprungMass_kg * ...
    parameters.gravity_mps2 * properties.sprungArm, ...
    'truck.rollStiffness_Nmprad is too low: the body would fall over under its own weight');
requirePositive(truckParameters.bodyWidth_m, 'truck.bodyWidth_m');
requirePositiveVector(parameters.tire.loadStiffness_prad, 'tire.loadStiffness_prad');
require(parameters.tire.friction > 0 && parameters.tire.friction <= 1.5, ...
    'tire.friction must be between 0 and 1.5');
require(parameters.tire.shapeFactor > 1 && parameters.tire.shapeFactor < 2, ...
    'tire.shapeFactor must be between 1 and 2');
require(parameters.tire.curvatureFactor < 1, 'tire.curvatureFactor must be below 1');
requirePositive(parameters.tire.relaxationLength_m, 'tire.relaxationLength_m');
requirePositive(parameters.steer.maxAngle_rad, 'steer.maxAngle_rad');
requirePositive(parameters.steer.maxRate_radps, 'steer.maxRate_radps');
requirePositive(parameters.steer.lag_s, 'steer.lag_s');
requirePositive(parameters.sim.step_s, 'sim.step_s');
require(isWholeNumber(1 / (parameters.sim.log_Hz * parameters.sim.step_s)), ...
    'sim.log_Hz must divide 1 / sim.step_s');
require(isWholeNumber(1 / (parameters.mpc.rate_Hz * parameters.sim.step_s)), ...
    'mpc.rate_Hz must divide 1 / sim.step_s');
require(isWholeNumber(1 / (parameters.driver.rate_Hz * parameters.sim.step_s)), ...
    'driver.rate_Hz must divide 1 / sim.step_s');
requirePositive(parameters.scenario.speed_mps, 'scenario.speed_mps');
requirePositive(parameters.scenario.obstacleDistance_m, 'scenario.obstacleDistance_m');
require(parameters.scenario.obstacleWidth_m < parameters.road.laneWidth_m, ...
    'scenario.obstacleWidth_m must be narrower than the lane');
require(parameters.mpc.ltrLimit > 0 && parameters.mpc.ltrLimit < 1, ...
    'mpc.ltrLimit must be between 0 and 1');
requirePositive(parameters.mpc.slipLimit_rad, 'mpc.slipLimit_rad');
require(isWholeNumber(parameters.mpc.horizonSteps) && parameters.mpc.horizonSteps >= 2, ...
    'mpc.horizonSteps must be a whole number of at least 2');
require(parameters.mpc.horizonSteps / parameters.mpc.rate_Hz * ...
    parameters.scenario.speed_mps > parameters.scenario.obstacleDistance_m + ...
    properties.halfLength(1), ...
    'mpc.horizonSteps is too short to see past the stopped car at the start');
requirePositive(parameters.driver.previewTime_s, 'driver.previewTime_s');
require(parameters.driver.reactionDelay_s >= 0, 'driver.reactionDelay_s must not be negative');
requirePositive(parameters.threshold.steerRate_radps, 'threshold.steerRate_radps');
end

function require(condition, message)
if ~condition
    error('truck:invalidParameter', '%s', message);
end
end

function requirePositive(value, name)
require(isscalar(value) && isfinite(value) && value > 0, ...
    sprintf('%s must be a positive number', name));
end

function requirePositiveVector(value, name)
require(numel(value) == 2 && all(isfinite(value)) && all(value > 0), ...
    sprintf('%s must be two positive numbers, [front, rear]', name));
end

function result = isWholeNumber(value)
result = abs(value - round(value)) < 1e-9;
end
