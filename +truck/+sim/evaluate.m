function result = evaluate(run, parameters)
%EVALUATE Outcome of a swerve run: peak load transfer ratio, wheel lift, the smallest gap between
%   the truck's right side and the stopped car (negative means they hit), and how far any corner of
%   the truck went past either edge of the road (positive means it left the road).
properties = truck.model.vehicleProperties(parameters);
road = truck.sim.scene(parameters);
cosHeading = cos(run.heading);
sinHeading = sin(run.heading);
gap = inf;
for station = [linspace(-properties.halfLength(2), properties.halfLength(1), 41)]
    x = run.X + station * cosHeading;
    rightSide = run.Y + station * sinHeading - properties.halfWidth * cosHeading;
    alongside = x >= road.obstacleStart & x <= road.obstacleEnd;
    if any(alongside)
        gap = min(gap, min(rightSide(alongside) - road.obstacleLeftSide));
    end
end
corners = [properties.halfLength(1), -properties.halfLength(2)];
leftMost = max(run.Y + corners .* sinHeading + properties.halfWidth * cosHeading, [], 2);
rightMost = min(run.Y + corners .* sinHeading - properties.halfWidth * cosHeading, [], 2);
result.peakLtr = max(abs(run.ltr));
result.wheelsLifted = run.wheelsLifted;
result.reachedObstacle = max(run.X) + properties.halfLength(1) >= road.obstacleStart;
result.obstacleGap_m = gap;
result.hitObstacle = gap < 0;
result.leftEdgeExcess_m = max(leftMost - road.leftEdge);
result.rightEdgeExcess_m = max(road.rightEdge - rightMost);
result.leftRoad = result.leftEdgeExcess_m > 0 || result.rightEdgeExcess_m > 0;
result.peakLateralAcceleration_g = max(abs(run.lateralAcceleration)) / parameters.gravity_mps2;
end
