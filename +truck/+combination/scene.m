function s = scene(p)
%SCENE Geometry of the combination's swerve, as truck.sim.scene but measured from the tractor's bumper.
c = p.combination;
w = p.road.laneWidth_m;
s.rightEdge = -w / 2;
s.leftEdge = 3 * w / 2;
s.targetLane = w;
s.obstacleStart = c.steerAxle_m + c.frontOverhang_m + p.scenario.obstacleDistance_m;
s.obstacleEnd = s.obstacleStart + p.scenario.obstacleLength_m;
s.obstacleLeftSide = p.scenario.obstacleWidth_m / 2;
end
