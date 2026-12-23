function result = evaluate(run, p)
%EVALUATE Outcome of a swerve by the combination: peak load transfer of the drive and trailer axles, the
%   smallest space between either unit and the stopped car, and how far either unit went past the road's
%   edges. Negative space is a collision and positive excess means it left the road.
c = p.combination;
s = truck.combination.scene(p);
x = run.state(:, 1);
y = run.state(:, 2);
heading = run.state(:, 3);
trailerHeading = heading + run.state(:, 4);
hitch = [x - c.hitch_m * cos(heading), y - c.hitch_m * sin(heading)];
units = {[x, y], heading, linspace(-c.hitch_m, c.steerAxle_m + c.frontOverhang_m, 25); hitch, trailerHeading, linspace(-c.trailerRear_m, 0.5, 61)};
halfWidth = c.bodyWidth_m / 2;
[space, leftExcess, rightExcess] = deal(inf, -inf, -inf);
for unit = 1:2
    [base, angle, stations] = units{unit, :};
    along = base(:, 1) + stations .* cos(angle);
    right = base(:, 2) + stations .* sin(angle) - halfWidth * cos(angle);
    left = right + 2 * halfWidth * cos(angle);
    beside = along >= s.obstacleStart & along <= s.obstacleEnd;
    if any(beside(:))
        space = min(space, min(right(beside)) - s.obstacleLeftSide);
    end
    leftExcess = max(leftExcess, max(left(:)) - s.leftEdge);
    rightExcess = max(rightExcess, s.rightEdge - min(right(:)));
end
result.peakLtr = max(abs(run.rearLtr));
result.lifted = run.lifted;
result.obstacleSpace_m = space;
result.leftEdgeExcess_m = leftExcess;
result.rightEdgeExcess_m = rightExcess;
result.succeeded = ~run.lifted && ~run.jackknifed && space > 0 && max(leftExcess, rightExcess) <= 0;
end
