function [rate, out] = derivative(state, input, properties, parameters)
%DERIVATIVE Yaw-roll dynamics of a tractor and semitrailer with braked wheels and an optional liquid
%   load. state: 1 X, 2 Y (tractor center of mass on the ground), 3 tractor heading, 4 trailer
%   heading minus tractor heading, 5 tractor roll, 6 trailer roll, 7 liquid angle, 8 forward and 9
%   lateral speed of the tractor, 10 tractor and 11 trailer yaw rate, 12 tractor and 13 trailer roll
%   rate, 14 liquid angle rate, 15 road-wheel angle, 16:18 tire slip angles, 19:24 wheel speeds and
%   25:30 brake torques in the order [steer, drive, trailer] left then right, 31 lagged forward
%   acceleration. Headings are counterclockwise, lateral is left, and roll and liquid angles are
%   positive to the right. input.steer (rad), input.brakeTorque (6 values, N m), input.driveForce_N
%   from the engine, and input.sideForce_N on the trailer's side.
%
%   Each unit's velocity follows from the generalized speeds [u; v; r1; r2; p1; p2; liquid rate]
%   because the hitch point, which sits above both roll axes, moves the same in both units.
%   Projecting each unit's equations through those relations removes the hitch force.
combination = parameters.combination;
gravity = properties.gravity;
delta = state(4);
roll = state(5:6);
speeds = state(8:14);
forwardSpeed = speeds(1);
yawRates = speeds(3:4);
steer = state(15);
slip = state(16:18).';
wheelSpeed = reshape(state(19:24), 2, 3);
brake = reshape(state(25:30), 2, 3);
cosSteer = cos(delta);
sinSteer = sin(delta);

% Rows: forward, lateral, yaw rate and roll rate of each unit; then the liquid's rate.
tractorMap = [1, 0, 0, 0, 0, 0, 0; 0, 1, 0, 0, 0, 0, 0; 0, 0, 1, 0, 0, 0, 0; 0, 0, 0, 0, 1, 0, 0];
hitchRow = [0, 1, -combination.hitch_m, 0, -properties.hitchArm(1), 0, 0];
forwardRow = [1, 0, 0, 0, 0, 0, 0];
trailerMap = [ ...
    cosSteer * forwardRow + sinSteer * hitchRow; ...
    -sinSteer * forwardRow + cosSteer * hitchRow + ...
        [0, 0, 0, -combination.hitchToTrailerCg_m, 0, properties.hitchArm(2), 0]; ...
    0, 0, 0, 1, 0, 0, 0; ...
    0, 0, 0, 0, 0, 1, 0];
trailerSpeeds = trailerMap * speeds;
swing = yawRates(2) - yawRates(1);
hitchLateral = hitchRow * speeds;
tractorBias = [-yawRates(1) * speeds(2); yawRates(1) * forwardSpeed];
trailerBias = [swing * (-sinSteer * forwardSpeed + cosSteer * hitchLateral) - ...
    yawRates(2) * trailerSpeeds(2);
    swing * (-cosSteer * forwardSpeed - sinSteer * hitchLateral) + yawRates(2) * trailerSpeeds(1)];

% Tire kinematics.
axleLateral = [speeds(2) + properties.axleX(1) * yawRates(1), ...
    speeds(2) + properties.axleX(2) * yawRates(1), ...
    trailerSpeeds(2) + properties.axleX(3) * yawRates(2)];
axleForward = [forwardSpeed, forwardSpeed, trailerSpeeds(1)];
pointing = [steer, 0, 0];
kinematicSlip = atan2(axleLateral, max(axleForward, 0.5)) - pointing;
slipRate = max(axleForward, 0.5) / parameters.tire.relaxationLength_m .* (kinematicSlip - slip);

deceleration = -state(31);
[axleLoad, hitchLoad] = shiftedLoads(deceleration, properties, combination);
suspension = combination.rollStiffness_Nmprad .* [roll(1), roll(1), roll(2)] + ...
    combination.rollDamping_Nmsprad .* speeds([5, 5, 6]).';
rollAxis = combination.rollAxisHeight_m([1, 1, 2]);
transfer = suspension ./ properties.track;
halfNominal = properties.axleLoad / 2;
for pass = 1:3
    wheelLoad = max([axleLoad / 2 - transfer; axleLoad / 2 + transfer], 0);
    [forward, sideways] = tireForces([slip;
        slip], wheelSpeed, [axleForward;
        axleForward], wheelLoad, [halfNominal;
        halfNominal], parameters);
    axleSide = sum(sideways, 1) .* cos(pointing) + sum(forward, 1) .* sin(pointing);
    transfer = (suspension + rollAxis .* axleSide) ./ properties.track;
end
axleBack = sum(forward, 1) .* cos(pointing) - sum(sideways, 1) .* sin(pointing);
differential = (forward(2, :) - forward(1, :)) .* properties.track / 2;

hitchMoment = combination.hitchRollStiffness_Nmprad * (roll(1) - roll(2)) + ...
    combination.hitchRollDamping_Nmsprad * (speeds(5) - speeds(6));
liquid = properties.liquidMass;
sprung = combination.sprungMass_kg;
tractorForce = [ ...
    axleBack(1) + axleBack(2) + input.driveForce_N; ...
    axleSide(1) + axleSide(2); ...
    properties.axleX(1) * axleSide(1) + properties.axleX(2) * axleSide(2) + differential(1) + ...
        differential(2); ...
    sprung(1) * gravity * properties.arm(1) * sin(roll(1)) - suspension(1) - suspension(2) - ...
        hitchMoment + hitchLoad * properties.hitchArm(1) * sin(roll(1))];
side = input.sideForce_N;
trailerForce = [ ...
    axleBack(3); ...
    axleSide(3) + side; ...
    properties.axleX(3) * axleSide(3) + differential(3); ...
    sprung(2) * gravity * properties.arm(2) * sin(roll(2)) - suspension(3) + hitchMoment - ...
        hitchLoad * properties.hitchArm(2) * sin(roll(2)) ...
        + liquid * gravity * properties.pivotArm * sin(roll(2)) - ...
            side * (combination.wind.centerHeight_m - combination.rollAxisHeight_m(2))];

tractorMass = unitMatrix(properties.unitMass(1), sprung(1) * properties.arm(1), ...
    combination.yawInertia_kgm2(1), properties.sprungRollInertia(1));
trailerMass = unitMatrix(properties.unitMass(2), sprung(2) * properties.arm(2), ...
    combination.yawInertia_kgm2(2), properties.sprungRollInertia(2));
massMatrix = tractorMap' * tractorMass * tractorMap + trailerMap' * trailerMass * trailerMap;
right = tractorMap' * (tractorForce - tractorMass * [tractorBias;
    0;
    0]) + trailerMap' * (trailerForce - trailerMass * [trailerBias;
    0;
    0]);
if liquid > 0
    % The liquid is a point mass hanging from a pivot in the trailer, at the trailer's center of
    % mass.
    angle = state(7);
    length = combination.liquid.length_m;
    liquidMap = [trailerMap(1, :);
        trailerMap(2, :) - [0, 0, 0, 0, 0, properties.pivotArm, 0] - ...
            [0, 0, 0, 0, 0, 0, length * cos(angle)]];
    liquidBias = trailerBias + [0; length * sin(angle) * speeds(7)^2];
    damping = 2 * combination.liquid.dampingRatio * liquid * length^2 * ...
        sqrt(combination.liquid.swingInertiaRatio * gravity / length);
    massMatrix = massMatrix + liquid * (liquidMap' * liquidMap) + ...
        diag([0, 0, 0, 0, 0, 0, liquid * length^2 * ...
        (sin(angle)^2 + combination.liquid.swingInertiaRatio - 1)]);
    liftBias = length * cos(angle) * speeds(7)^2;
    right = right - liquid * liquidMap' * liquidBias;
    right(7) = right(7) - liquid * gravity * length * sin(angle) - damping * speeds(7) - ...
        liquid * length * sin(angle) * liftBias;
else
    massMatrix(7, 7) = 1;
end
acceleration = massMatrix \ right;

steerCommand = min(max(input.steer, -parameters.steer.maxAngle_rad), parameters.steer.maxAngle_rad);
steerRate = min(max((steerCommand - steer) / parameters.steer.lag_s, ...
    -parameters.steer.maxRate_radps), parameters.steer.maxRate_radps);
holding = brake .* tanh(wheelSpeed / 0.5);
wheelRate = (-forward * combination.wheelRadius_m - holding) ./ combination.wheelInertia_kgm2;
brakeRate = (reshape(input.brakeTorque, 2, 3) - brake) / combination.brakeLag_s;
forwardAcceleration = acceleration(1) + tractorBias(1);

heading = state(3);
rate = [ ...
    forwardSpeed * cos(heading) - speeds(2) * sin(heading); ...
    forwardSpeed * sin(heading) + speeds(2) * cos(heading); ...
    yawRates(1); swing; speeds(5); speeds(6); speeds(7); acceleration; steerRate; slipRate.'; ...
        wheelRate(:); brakeRate(:); ...
    (forwardAcceleration - state(31)) / combination.loadTransferLag_s];
if nargout > 1
    out.axleLtr = 2 * transfer ./ axleLoad;
    out.ltr = 2 * sum(transfer) / sum(axleLoad);
    % The steer axle lifts late and little, so tipping is judged on the drive and trailer axles.
    out.rearLtr = 2 * sum(transfer(2:3)) / sum(axleLoad(2:3));
    trailerAcceleration = trailerMap(1:2, :) * acceleration + trailerBias;
    out.tractorLateralAcceleration = acceleration(2) + tractorBias(2);
    out.steerAxleLateralAcceleration = out.tractorLateralAcceleration + ...
        combination.steerAxle_m * acceleration(3);
    out.trailerLateralAcceleration = trailerAcceleration(2);
    out.wheelSlip = wheelSpeed * combination.wheelRadius_m ./ max([axleForward;
        axleForward], 0.5) - 1;
    out.deceleration = -forwardAcceleration;
end
end

function matrix = unitMatrix(mass, sprungMoment, yawInertia, rollInertia)
matrix = [mass, 0, 0, 0;
    0, mass, 0, -sprungMoment;
    0, 0, yawInertia, 0;
    0, -sprungMoment, 0, rollInertia];
end

function [axleLoad, hitchLoad] = shiftedLoads(deceleration, properties, combination)
% Vertical axle loads with braking's quasi-static shift. Each unit's brakes are taken to slow the
% load on its own axles, so the rest of the trailer pushes forward on the hitch.
gravity = properties.gravity;
trailerShift = properties.trailerMass * deceleration * ...
    (properties.trailerCgHeight - combination.hitchHeight_m) / combination.hitchToTrailerAxle_m;
trailerAxle = properties.axleLoad(3) - trailerShift;
hitchLoad = properties.trailerMass * gravity - trailerAxle;
push = properties.trailerMass * deceleration - trailerAxle * deceleration / gravity;
steer = (properties.unitMass(1) * gravity * combination.driveAxle_m + ...
    hitchLoad * (combination.driveAxle_m - combination.hitch_m) + ...
    properties.unitMass(1) * deceleration * properties.tractorCgHeight + ...
    push * combination.hitchHeight_m) / properties.wheelbase;
axleLoad = max([steer, properties.unitMass(1) * gravity + hitchLoad - steer, trailerAxle], 0);
end

function [forward, sideways] = tireForces(slip, wheelSpeed, travel, load, nominal, parameters)
% Magic Formula force along the combined slip direction, so braking and cornering share one friction
% limit.
combination = parameters.combination;
grip = parameters.tire.friction * load;
stiffness = combination.loadStiffness_prad .* nominal .* ...
    sin(2 * atan(load ./ (parameters.tire.loadShape * nominal)));
slipRatio = wheelSpeed * combination.wheelRadius_m ./ max(travel, 0.5) - 1;
along = combination.slipStiffnessRatio * slipRatio;
across = -slip;
combined = sqrt(along.^2 + across.^2) + 1e-9;
% A tire that slides forward, locked, keeps less of its peak grip than one that slides sideways.
shape = parameters.tire.shapeFactor + ...
    (combination.forwardShapeFactor - parameters.tire.shapeFactor) * (along ./ combined).^2;
scaledSlip = stiffness .* combined ./ max(shape .* grip, eps);
curvature = parameters.tire.curvatureFactor;
force = grip .* sin(shape .* atan(scaledSlip - curvature * (scaledSlip - atan(scaledSlip))));
forward = force .* along ./ combined;
sideways = force .* across ./ combined;
end
