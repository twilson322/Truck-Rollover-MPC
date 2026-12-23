function [rate, out] = plantDerivative(state, steerCommand, speed, properties, parameters)
%PLANTDERIVATIVE Time derivative of the truck's state at constant forward speed (m/s). state = [X;
%   Y; heading; lateralVelocity; yawRate; rollAngle; rollRate; steer; slipFront; slipRear]. X and Y
%   are ground position of the center of mass, heading and yaw rate are counterclockwise seen from
%   above, lateral velocity is to the left, and roll is positive when the body leans to the right,
%   which it does in a left turn. Steer is the road-wheel angle after the actuator's lag and rate
%   limit. The slip states lag the kinematic slip angles by the tires' relaxation length.
heading = state(3);
lateralSpeed = state(4);
yawRate = state(5);
roll = state(6);
rollRate = state(7);
steer = state(8);
slip = state(9:10).';

steerCommand = min(max(steerCommand, -parameters.steer.maxAngle_rad), ...
    parameters.steer.maxAngle_rad);
steerRate = min(max((steerCommand - steer) / parameters.steer.lag_s, ...
    -parameters.steer.maxRate_radps), parameters.steer.maxRate_radps);
kinematicSlip = [(lateralSpeed + properties.a * yawRate) / speed - steer, ...
    (lateralSpeed - properties.b * yawRate) / speed];
slipRate = speed / parameters.tire.relaxationLength_m * (kinematicSlip - slip);

[wheelLoad, transfer, axleForce, ltr] = truck.model.loads(slip, roll, rollRate, properties, ...
    parameters);
rightHandSide = [
    sum(axleForce) - properties.mass * speed * yawRate
    properties.a * axleForce(1) - properties.b * axleForce(2)
    properties.sprungMass * properties.sprungArm * ...
        (speed * yawRate + properties.gravity * sin(roll)) - ...
        sum(properties.rollStiffness) * roll - sum(properties.rollDamping) * rollRate];
acceleration = properties.massMatrix \ rightHandSide;

rate = [
    speed * cos(heading) - lateralSpeed * sin(heading)
    speed * sin(heading) + lateralSpeed * cos(heading)
    yawRate
    acceleration(1)
    acceleration(2)
    rollRate
    acceleration(3)
    steerRate
    slipRate.'];
if nargout > 1
    out.ltr = ltr;
    out.axleLtr = 2 * transfer ./ properties.axleLoad;
    out.lateralAcceleration = acceleration(1) + speed * yawRate;
    out.wheelLoad = wheelLoad;
    out.axleForce = axleForce;
end
end
