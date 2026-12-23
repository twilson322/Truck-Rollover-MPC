function road = scene(parameters)
%SCENE Geometry of the combination's swerve, as truck.sim.scene but measured from the tractor's
%bumper.
combination = parameters.combination;
laneWidth = parameters.road.laneWidth_m;
road.rightEdge = -laneWidth / 2;
road.leftEdge = 3 * laneWidth / 2;
road.targetLane = laneWidth;
road.obstacleStart = combination.steerAxle_m + combination.frontOverhang_m + ...
    parameters.scenario.obstacleDistance_m;
road.obstacleEnd = road.obstacleStart + parameters.scenario.obstacleLength_m;
road.obstacleLeftSide = parameters.scenario.obstacleWidth_m / 2;
end
