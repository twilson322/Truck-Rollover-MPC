function model = linearModel(speed, q, p)
%LINEARMODEL The yaw-roll model the MPC predicts with, linearized about straight driving at speed (m/s).
%   States z = [lateralPosition; heading; lateralVelocity; yawRate; rollAngle; rollRate; steer] with the
%   signs of plantDerivative, input w = steering rate. Tires are linear at their static-load cornering
%   stiffness and have no relaxation lag. model.ltr is the row that gives the load transfer ratio from z
%   with the same moment balance as the plant, and model.lateralAcceleration the row for it.
Cf = q.axleCorneringStiffness(1);
Cr = q.axleCorneringStiffness(2);
u = speed;
% Axle forces as rows acting on z: F = -C * slip.
frontForce = -Cf * [0, 0, 1 / u, q.a / u, 0, 0, -1];
rearForce = -Cr * [0, 0, 1 / u, -q.b / u, 0, 0, 0];
yawRateRow = [0, 0, 0, 1, 0, 0, 0];
rollRow = [0, 0, 0, 0, 1, 0, 0];
rollRateRow = [0, 0, 0, 0, 0, 1, 0];
rightHandSide = [
    frontForce + rearForce - q.mass * u * yawRateRow
    q.a * frontForce - q.b * rearForce
    q.sprungMass * q.sprungArm * (u * yawRateRow + q.gravity * rollRow) - sum(q.rollStiffness) * rollRow - sum(q.rollDamping) * rollRateRow];
acceleration = q.massMatrix \ rightHandSide;

A = zeros(7);
A(1, :) = [0, u, 1, 0, 0, 0, 0];
A(2, :) = yawRateRow;
A(3, :) = acceleration(1, :);
A(4, :) = acceleration(2, :);
A(5, :) = rollRateRow;
A(6, :) = acceleration(3, :);
B = [0; 0; 0; 0; 0; 0; 1];

lateralAccelerationRow = (frontForce + rearForce) / q.mass;
transfer = (q.rollStiffness(:) * rollRow + q.rollDamping(:) * rollRateRow + q.rollCenterHeight(:) .* [frontForce; rearForce] ...
    + (q.unsprungMass(:) .* (q.unsprungHeight - q.rollCenterHeight(:))) * lateralAccelerationRow) / q.track;
model.A = A;
model.B = B;
model.ltr = 2 * sum(transfer, 1) / sum(q.axleLoad);
model.lateralAcceleration = A(3, :) + u * yawRateRow;
model.speed = speed;
end
