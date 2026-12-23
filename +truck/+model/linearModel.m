function model = linearModel(speed, properties, parameters)
%LINEARMODEL The yaw-roll model the MPC predicts with, linearized about straight driving at speed
%   (m/s). States z = [lateralPosition; heading; lateralVelocity; yawRate; rollAngle; rollRate;
%   steer] with the signs of plantDerivative, input w = steering rate. Tires are linear at their
%   static-load cornering stiffness and have no relaxation lag. model.ltr is the row that gives the
%   load transfer ratio from z with the same moment balance as the plant, and
%   model.lateralAcceleration the row for it.
axleCorneringStiffness = properties.axleCorneringStiffness(1);
axleCorneringStiffnessParameters = properties.axleCorneringStiffness(2);
speed_mps = speed;
% Axle forces as rows acting on z: F = -C * slip.
frontForce = -axleCorneringStiffness * [0, 0, 1 / speed_mps, properties.a / speed_mps, 0, 0, -1];
rearForce = -axleCorneringStiffnessParameters * ...
    [0, 0, 1 / speed_mps, -properties.b / speed_mps, 0, 0, 0];
yawRateRow = [0, 0, 0, 1, 0, 0, 0];
rollRow = [0, 0, 0, 0, 1, 0, 0];
rollRateRow = [0, 0, 0, 0, 0, 1, 0];
rightHandSide = [
    frontForce + rearForce - properties.mass * speed_mps * yawRateRow
    properties.a * frontForce - properties.b * rearForce
    properties.sprungMass * properties.sprungArm * ...
        (speed_mps * yawRateRow + properties.gravity * rollRow) - ...
        sum(properties.rollStiffness) * rollRow - sum(properties.rollDamping) * rollRateRow];
acceleration = properties.massMatrix \ rightHandSide;

A = zeros(7);
A(1, :) = [0, speed_mps, 1, 0, 0, 0, 0];
A(2, :) = yawRateRow;
A(3, :) = acceleration(1, :);
A(4, :) = acceleration(2, :);
A(5, :) = rollRateRow;
A(6, :) = acceleration(3, :);
B = [0; 0; 0; 0; 0; 0; 1];

lateralAccelerationRow = (frontForce + rearForce) / properties.mass;
transfer = (properties.rollStiffness(:) * rollRow + properties.rollDamping(:) * rollRateRow + ...
    properties.rollCenterHeight(:) .* [frontForce; rearForce] ...
    + (properties.unsprungMass(:) .* ...
        (properties.unsprungHeight - properties.rollCenterHeight(:))) * ...
        lateralAccelerationRow) / properties.track;
model.A = A;
model.B = B;
model.ltr = 2 * sum(transfer, 1) / sum(properties.axleLoad);
model.lateralAcceleration = A(3, :) + speed_mps * yawRateRow;
model.speed = speed;
end
