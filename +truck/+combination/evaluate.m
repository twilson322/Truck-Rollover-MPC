function result = evaluate(run, parameters)
%EVALUATE Outcome of a swerve by the combination: peak load transfer of the drive and trailer axles,
%   the smallest space between either unit and the stopped car, and how far either unit went past
%   the road's edges. Negative space is a collision and positive excess means it left the road.
cosHeading = parameters.combination;
road = truck.combination.scene(parameters);
state = run.state(:, 1);
stateParameters = run.state(:, 2);
heading = run.state(:, 3);
trailerHeading = heading + run.state(:, 4);
hitch = [state - cosHeading.hitch_m * cos(heading), ...
    stateParameters - cosHeading.hitch_m * sin(heading)];
units = {[state, stateParameters], heading, ...
    linspace(-cosHeading.hitch_m, cosHeading.steerAxle_m + cosHeading.frontOverhang_m, 25);
    hitch, trailerHeading, linspace(-cosHeading.trailerRear_m, 0.5, 61)};
halfWidth = cosHeading.bodyWidth_m / 2;
[space, leftExcess, rightExcess] = deal(inf, -inf, -inf);
for unit = 1:2
    [base, angle, stations] = units{unit, :};
    along = base(:, 1) + stations .* cos(angle);
    right = base(:, 2) + stations .* sin(angle) - halfWidth * cos(angle);
    left = right + 2 * halfWidth * cos(angle);
    beside = along >= road.obstacleStart & along <= road.obstacleEnd;
    if any(beside(:))
        space = min(space, min(right(beside)) - road.obstacleLeftSide);
    end
    leftExcess = max(leftExcess, max(left(:)) - road.leftEdge);
    rightExcess = max(rightExcess, road.rightEdge - min(right(:)));
end
result.peakLtr = max(abs(run.rearLtr));
result.lifted = run.lifted;
result.obstacleSpace_m = space;
result.leftEdgeExcess_m = leftExcess;
result.rightEdgeExcess_m = rightExcess;
result.succeeded = ~run.lifted && ~run.jackknifed && space > 0 && max(leftExcess, rightExcess) <= 0;
end
