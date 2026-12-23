function scene = scene(parameters)
%SCENE Geometry of the emergency swerve in ground coordinates with the origin at the truck's center
%   of mass at the start. The truck drives along +X in the right lane, whose center is Y = 0, and a
%   stopped car blocks that lane obstacleDistance_m ahead of the truck's front bumper. The left lane
%   is the escape.
properties = truck.model.vehicleProperties(parameters);
laneWidth = parameters.road.laneWidth_m;
scene.rightEdge = -laneWidth / 2;
scene.leftEdge = 3 * laneWidth / 2;
scene.targetLane = laneWidth;
scene.obstacleStart = properties.halfLength(1) + parameters.scenario.obstacleDistance_m;
scene.obstacleEnd = scene.obstacleStart + parameters.scenario.obstacleLength_m;
scene.obstacleLeftSide = parameters.scenario.obstacleWidth_m / 2;
scene.obstacleRightSide = -parameters.scenario.obstacleWidth_m / 2;
end
