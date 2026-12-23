function scene = scene(p)
%SCENE Geometry of the emergency swerve in ground coordinates with the origin at the truck's center of
%   mass at the start. The truck drives along +X in the right lane, whose center is Y = 0, and a stopped
%   car blocks that lane obstacleDistance_m ahead of the truck's front bumper. The left lane is the escape.
q = truck.model.vehicleProperties(p);
w = p.road.laneWidth_m;
scene.rightEdge = -w / 2;
scene.leftEdge = 3 * w / 2;
scene.targetLane = w;
scene.obstacleStart = q.halfLength(1) + p.scenario.obstacleDistance_m;
scene.obstacleEnd = scene.obstacleStart + p.scenario.obstacleLength_m;
scene.obstacleLeftSide = p.scenario.obstacleWidth_m / 2;
scene.obstacleRightSide = -p.scenario.obstacleWidth_m / 2;
end
