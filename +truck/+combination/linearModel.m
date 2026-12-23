function model = linearModel(speed, parameters)
%LINEARMODEL The combination's lateral dynamics at speed (m/s), linearized about straight driving by
%   central differences of the full model. The tires' relaxation lag is removed by holding each slip
%   angle at its steady value. Input is the steering command (rad). model.states names the kept
%   states, model.A and model.B their dynamics, and the remaining fields are rows that give outputs
%   from the states: ltr (drive and trailer axles), slip (one row per axle group) and
%   trailerAcceleration.
properties = truck.combination.vehicleProperties(parameters);
keep = [2, 3, 4, 5, 6, 9, 10, 11, 12, 13, 15];
model.states = {'Y', 'heading', 'articulation', 'tractorRoll', 'trailerRoll', 'lateralVelocity', ...
    'tractorYawRate', 'trailerYawRate', 'tractorRollRate', 'trailerRollRate', 'steer'};
if properties.liquidMass > 0
    keep = [keep, 7, 14];
    model.states = [model.states, {'liquidAngle', 'liquidRate'}];
end
slipStates = 16:18;
rest = zeros(31, 1);
rest(8) = speed;
rest(19:24) = speed / parameters.combination.wheelRadius_m;
varied = [keep, slipStates];
small = 1e-5;
idle = struct('steer', 0, 'brakeTorque', zeros(6, 1), 'sideForce_N', 0, 'driveForce_N', 0);
n = numel(varied);
jacobian = zeros(n);
outputs = zeros(2, n);
for k = 1:n
    offset = zeros(31, 1);
    offset(varied(k)) = small;
    [raised, raisedOutputs] = truck.combination.derivative(rest + offset, idle, properties, ...
        parameters);
    [down, loweredOutputs] = truck.combination.derivative(rest - offset, idle, properties, ...
        parameters);
    jacobian(:, k) = (raised(varied) - down(varied)) / (2 * small);
    outputs(:, k) = ([raisedOutputs.rearLtr;
        raisedOutputs.trailerLateralAcceleration] - [loweredOutputs.rearLtr;
        loweredOutputs.trailerLateralAcceleration]) / (2 * small);
end
m = numel(keep);
slow = 1:m;
fast = m + 1:n;
slipRows = -jacobian(fast, fast) \ jacobian(fast, slow);
model.keep = keep;
model.A = jacobian(slow, slow) + jacobian(slow, fast) * slipRows;
model.B = zeros(m, 1);
steerRow = strcmp(model.states, 'steer');
model.B(steerRow) = 1 / parameters.steer.lag_s;
model.slip = slipRows;
model.ltr = outputs(1, slow) + outputs(1, fast) * slipRows;
model.trailerAcceleration = outputs(2, slow) + outputs(2, fast) * slipRows;
model.speed = speed;
end
