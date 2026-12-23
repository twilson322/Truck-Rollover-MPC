function [rate, out] = derivative(state, input, q, p)
%DERIVATIVE Yaw-roll dynamics of a tractor and semitrailer with braked wheels and an optional liquid load.
%   state: 1 X, 2 Y (tractor center of mass on the ground), 3 tractor heading, 4 trailer heading minus
%   tractor heading, 5 tractor roll, 6 trailer roll, 7 liquid angle, 8 forward and 9 lateral speed of the
%   tractor, 10 tractor and 11 trailer yaw rate, 12 tractor and 13 trailer roll rate, 14 liquid angle
%   rate, 15 road-wheel angle, 16:18 tire slip angles, 19:24 wheel speeds and 25:30 brake torques in the
%   order [steer, drive, trailer] left then right, 31 lagged forward acceleration.
%   Headings are counterclockwise, lateral is left, and roll and liquid angles are positive to the right.
%   input.steer (rad), input.brakeTorque (6 values, N m), input.driveForce_N from the engine, and
%   input.sideForce_N on the trailer's side.
%
%   Each unit's velocity follows from the generalized speeds [u; v; r1; r2; p1; p2; liquid rate] because
%   the hitch point, which sits above both roll axes, moves the same in both units. Projecting each
%   unit's equations through those relations removes the hitch force.
c = p.combination;
g = q.gravity;
delta = state(4);
roll = state(5:6);
speeds = state(8:14);
u = speeds(1);
r = speeds(3:4);
steer = state(15);
slip = state(16:18).';
wheelSpeed = reshape(state(19:24), 2, 3);
brake = reshape(state(25:30), 2, 3);
cd = cos(delta);
sd = sin(delta);

% Rows: forward, lateral, yaw rate and roll rate of each unit; then the liquid's rate.
tractorMap = [1, 0, 0, 0, 0, 0, 0; 0, 1, 0, 0, 0, 0, 0; 0, 0, 1, 0, 0, 0, 0; 0, 0, 0, 0, 1, 0, 0];
hitchRow = [0, 1, -c.hitch_m, 0, -q.hitchArm(1), 0, 0];
forwardRow = [1, 0, 0, 0, 0, 0, 0];
trailerMap = [ ...
    cd * forwardRow + sd * hitchRow; ...
    -sd * forwardRow + cd * hitchRow + [0, 0, 0, -c.hitchToTrailerCg_m, 0, q.hitchArm(2), 0]; ...
    0, 0, 0, 1, 0, 0, 0; ...
    0, 0, 0, 0, 0, 1, 0];
trailerSpeeds = trailerMap * speeds;
swing = r(2) - r(1);
hitchLateral = hitchRow * speeds;
tractorBias = [-r(1) * speeds(2); r(1) * u];
trailerBias = [swing * (-sd * u + cd * hitchLateral) - r(2) * trailerSpeeds(2); swing * (-cd * u - sd * hitchLateral) + r(2) * trailerSpeeds(1)];

% Tire kinematics.
axleLateral = [speeds(2) + q.axleX(1) * r(1), speeds(2) + q.axleX(2) * r(1), trailerSpeeds(2) + q.axleX(3) * r(2)];
axleForward = [u, u, trailerSpeeds(1)];
pointing = [steer, 0, 0];
kinematicSlip = atan2(axleLateral, max(axleForward, 0.5)) - pointing;
slipRate = max(axleForward, 0.5) / p.tire.relaxationLength_m .* (kinematicSlip - slip);

deceleration = -state(31);
[axleLoad, hitchLoad] = shiftedLoads(deceleration, q, c);
suspension = c.rollStiffness_Nmprad .* [roll(1), roll(1), roll(2)] + c.rollDamping_Nmsprad .* speeds([5, 5, 6]).';
rollAxis = c.rollAxisHeight_m([1, 1, 2]);
transfer = suspension ./ q.track;
halfNominal = q.axleLoad / 2;
for pass = 1:3
    wheelLoad = max([axleLoad / 2 - transfer; axleLoad / 2 + transfer], 0);
    [forward, sideways] = tireForces([slip; slip], wheelSpeed, [axleForward; axleForward], wheelLoad, [halfNominal; halfNominal], p);
    axleSide = sum(sideways, 1) .* cos(pointing) + sum(forward, 1) .* sin(pointing);
    transfer = (suspension + rollAxis .* axleSide) ./ q.track;
end
axleBack = sum(forward, 1) .* cos(pointing) - sum(sideways, 1) .* sin(pointing);
differential = (forward(2, :) - forward(1, :)) .* q.track / 2;

hitchMoment = c.hitchRollStiffness_Nmprad * (roll(1) - roll(2)) + c.hitchRollDamping_Nmsprad * (speeds(5) - speeds(6));
liquid = q.liquidMass;
sprung = c.sprungMass_kg;
tractorForce = [ ...
    axleBack(1) + axleBack(2) + input.driveForce_N; ...
    axleSide(1) + axleSide(2); ...
    q.axleX(1) * axleSide(1) + q.axleX(2) * axleSide(2) + differential(1) + differential(2); ...
    sprung(1) * g * q.arm(1) * sin(roll(1)) - suspension(1) - suspension(2) - hitchMoment + hitchLoad * q.hitchArm(1) * sin(roll(1))];
side = input.sideForce_N;
trailerForce = [ ...
    axleBack(3); ...
    axleSide(3) + side; ...
    q.axleX(3) * axleSide(3) + differential(3); ...
    sprung(2) * g * q.arm(2) * sin(roll(2)) - suspension(3) + hitchMoment - hitchLoad * q.hitchArm(2) * sin(roll(2)) ...
        + liquid * g * q.pivotArm * sin(roll(2)) - side * (c.wind.centerHeight_m - c.rollAxisHeight_m(2))];

tractorMass = unitMatrix(q.unitMass(1), sprung(1) * q.arm(1), c.yawInertia_kgm2(1), q.sprungRollInertia(1));
trailerMass = unitMatrix(q.unitMass(2), sprung(2) * q.arm(2), c.yawInertia_kgm2(2), q.sprungRollInertia(2));
massMatrix = tractorMap' * tractorMass * tractorMap + trailerMap' * trailerMass * trailerMap;
right = tractorMap' * (tractorForce - tractorMass * [tractorBias; 0; 0]) + trailerMap' * (trailerForce - trailerMass * [trailerBias; 0; 0]);
if liquid > 0
    % The liquid is a point mass hanging from a pivot in the trailer, at the trailer's center of mass.
    angle = state(7);
    length = c.liquid.length_m;
    liquidMap = [trailerMap(1, :); trailerMap(2, :) - [0, 0, 0, 0, 0, q.pivotArm, 0] - [0, 0, 0, 0, 0, 0, length * cos(angle)]];
    liquidBias = trailerBias + [0; length * sin(angle) * speeds(7)^2];
    damping = 2 * c.liquid.dampingRatio * liquid * length^2 * sqrt(c.liquid.swingInertiaRatio * g / length);
    massMatrix = massMatrix + liquid * (liquidMap' * liquidMap) + diag([0, 0, 0, 0, 0, 0, liquid * length^2 * (sin(angle)^2 + c.liquid.swingInertiaRatio - 1)]);
    liftBias = length * cos(angle) * speeds(7)^2;
    right = right - liquid * liquidMap' * liquidBias;
    right(7) = right(7) - liquid * g * length * sin(angle) - damping * speeds(7) - liquid * length * sin(angle) * liftBias;
else
    massMatrix(7, 7) = 1;
end
acceleration = massMatrix \ right;

steerCommand = min(max(input.steer, -p.steer.maxAngle_rad), p.steer.maxAngle_rad);
steerRate = min(max((steerCommand - steer) / p.steer.lag_s, -p.steer.maxRate_radps), p.steer.maxRate_radps);
holding = brake .* tanh(wheelSpeed / 0.5);
wheelRate = (-forward * c.wheelRadius_m - holding) ./ c.wheelInertia_kgm2;
brakeRate = (reshape(input.brakeTorque, 2, 3) - brake) / c.brakeLag_s;
forwardAcceleration = acceleration(1) + tractorBias(1);

heading = state(3);
rate = [ ...
    u * cos(heading) - speeds(2) * sin(heading); ...
    u * sin(heading) + speeds(2) * cos(heading); ...
    r(1); swing; speeds(5); speeds(6); speeds(7); acceleration; steerRate; slipRate.'; wheelRate(:); brakeRate(:); ...
    (forwardAcceleration - state(31)) / c.loadTransferLag_s];
if nargout > 1
    out.axleLtr = 2 * transfer ./ axleLoad;
    out.ltr = 2 * sum(transfer) / sum(axleLoad);
    % The steer axle lifts late and little, so tipping is judged on the drive and trailer axles.
    out.rearLtr = 2 * sum(transfer(2:3)) / sum(axleLoad(2:3));
    trailerAcceleration = trailerMap(1:2, :) * acceleration + trailerBias;
    out.tractorLateralAcceleration = acceleration(2) + tractorBias(2);
    out.steerAxleLateralAcceleration = out.tractorLateralAcceleration + c.steerAxle_m * acceleration(3);
    out.trailerLateralAcceleration = trailerAcceleration(2);
    out.wheelSlip = wheelSpeed * c.wheelRadius_m ./ max([axleForward; axleForward], 0.5) - 1;
    out.deceleration = -forwardAcceleration;
end
end

function M = unitMatrix(mass, sprungMoment, yawInertia, rollInertia)
M = [mass, 0, 0, 0; 0, mass, 0, -sprungMoment; 0, 0, yawInertia, 0; 0, -sprungMoment, 0, rollInertia];
end

function [axleLoad, hitchLoad] = shiftedLoads(deceleration, q, c)
% Vertical axle loads with braking's quasi-static shift. Each unit's brakes are taken to slow the load on
% its own axles, so the rest of the trailer pushes forward on the hitch.
g = q.gravity;
trailerShift = q.trailerMass * deceleration * (q.trailerCgHeight - c.hitchHeight_m) / c.hitchToTrailerAxle_m;
trailerAxle = q.axleLoad(3) - trailerShift;
hitchLoad = q.trailerMass * g - trailerAxle;
push = q.trailerMass * deceleration - trailerAxle * deceleration / g;
steer = (q.unitMass(1) * g * c.driveAxle_m + hitchLoad * (c.driveAxle_m - c.hitch_m) + q.unitMass(1) * deceleration * q.tractorCgHeight + push * c.hitchHeight_m) / q.wheelbase;
axleLoad = max([steer, q.unitMass(1) * g + hitchLoad - steer, trailerAxle], 0);
end

function [forward, sideways] = tireForces(slip, wheelSpeed, travel, load, nominal, p)
% Magic Formula force along the combined slip direction, so braking and cornering share one friction limit.
c = p.combination;
grip = p.tire.friction * load;
stiffness = c.loadStiffness_prad .* nominal .* sin(2 * atan(load ./ (p.tire.loadShape * nominal)));
slipRatio = wheelSpeed * c.wheelRadius_m ./ max(travel, 0.5) - 1;
along = c.slipStiffnessRatio * slipRatio;
across = -slip;
combined = sqrt(along.^2 + across.^2) + 1e-9;
% A tire that slides forward, locked, keeps less of its peak grip than one that slides sideways.
shape = p.tire.shapeFactor + (c.forwardShapeFactor - p.tire.shapeFactor) * (along ./ combined).^2;
x = stiffness .* combined ./ max(shape .* grip, eps);
curvature = p.tire.curvatureFactor;
force = grip .* sin(shape .* atan(x - curvature * (x - atan(x))));
forward = force .* along ./ combined;
sideways = force .* across ./ combined;
end
