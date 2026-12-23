function result = evaluate(run, p)
%EVALUATE Outcome of a swerve run: peak load transfer ratio, wheel lift, the smallest gap between the
%   truck's right side and the stopped car (negative means they hit), and how far any corner of the truck
%   went past either edge of the road (positive means it left the road).
q = truck.model.vehicleProperties(p);
s = truck.sim.scene(p);
c = cos(run.heading);
n = sin(run.heading);
gap = inf;
for station = [linspace(-q.halfLength(2), q.halfLength(1), 41)]
    x = run.X + station * c;
    rightSide = run.Y + station * n - q.halfWidth * c;
    alongside = x >= s.obstacleStart & x <= s.obstacleEnd;
    if any(alongside)
        gap = min(gap, min(rightSide(alongside) - s.obstacleLeftSide));
    end
end
corners = [q.halfLength(1), -q.halfLength(2)];
leftMost = max(run.Y + corners .* n + q.halfWidth * c, [], 2);
rightMost = min(run.Y + corners .* n - q.halfWidth * c, [], 2);
result.peakLtr = max(abs(run.ltr));
result.wheelsLifted = run.wheelsLifted;
result.reachedObstacle = max(run.X) + q.halfLength(1) >= s.obstacleStart;
result.obstacleGap_m = gap;
result.hitObstacle = gap < 0;
result.leftEdgeExcess_m = max(leftMost - s.leftEdge);
result.rightEdgeExcess_m = max(s.rightEdge - rightMost);
result.leftRoad = result.leftEdgeExcess_m > 0 || result.rightEdgeExcess_m > 0;
result.peakLateralAcceleration_g = max(abs(run.lateralAcceleration)) / p.gravity_mps2;
end
