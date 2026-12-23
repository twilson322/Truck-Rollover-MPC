function [rate, out] = plantDerivative(state, steerCommand, speed, q, p)
%PLANTDERIVATIVE Time derivative of the truck's state at constant forward speed (m/s).
%   state = [X; Y; heading; lateralVelocity; yawRate; rollAngle; rollRate; steer; slipFront; slipRear].
%   X and Y are ground position of the center of mass, heading and yaw rate are counterclockwise seen from
%   above, lateral velocity is to the left, and roll is positive when the body leans to the right, which it
%   does in a left turn. Steer is the road-wheel angle after the actuator's lag and rate limit. The slip
%   states lag the kinematic slip angles by the tires' relaxation length.
heading = state(3);
v = state(4);
r = state(5);
roll = state(6);
rollRate = state(7);
steer = state(8);
slip = state(9:10).';

steerCommand = min(max(steerCommand, -p.steer.maxAngle_rad), p.steer.maxAngle_rad);
steerRate = min(max((steerCommand - steer) / p.steer.lag_s, -p.steer.maxRate_radps), p.steer.maxRate_radps);
kinematicSlip = [(v + q.a * r) / speed - steer, (v - q.b * r) / speed];
slipRate = speed / p.tire.relaxationLength_m * (kinematicSlip - slip);

[wheelLoad, transfer, axleForce, ltr] = truck.model.loads(slip, roll, rollRate, q, p);
rightHandSide = [
    sum(axleForce) - q.mass * speed * r
    q.a * axleForce(1) - q.b * axleForce(2)
    q.sprungMass * q.sprungArm * (speed * r + q.gravity * sin(roll)) - sum(q.rollStiffness) * roll - sum(q.rollDamping) * rollRate];
acceleration = q.massMatrix \ rightHandSide;

rate = [
    speed * cos(heading) - v * sin(heading)
    speed * sin(heading) + v * cos(heading)
    r
    acceleration(1)
    acceleration(2)
    rollRate
    acceleration(3)
    steerRate
    slipRate.'];
if nargout > 1
    out.ltr = ltr;
    out.axleLtr = 2 * transfer ./ q.axleLoad;
    out.lateralAcceleration = acceleration(1) + speed * r;
    out.wheelLoad = wheelLoad;
    out.axleForce = axleForce;
end
end
