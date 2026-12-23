function controller = mpcController(parameters)
%MPCCONTROLLER Linear time-varying MPC for the swerve. Every step it relinearizes the yaw-roll model
%   at the current speed, predicts parameters.mpc.horizonSteps steps, and solves a QP over the
%   steering rates for:
%     - reaching the left lane's center with small heading, yaw rate, steering and steering rate,
%     - |LTR| below parameters.mpc.ltrLimit, with LTR predicted from the model's own states,
%     - every corner of the truck on the road, and its right side clear of the stopped car while
%       alongside,
%     - each axle's slip angle inside the range where the model's linear tires hold,
%     - steering angle and rate inside the actuator's limits.
%   The model adds the steering actuator's lag to the yaw-roll model: the MPC commands the steering
%   angle through its rate, and the road wheels follow with a first-order lag. The LTR, slip, road
%   and obstacle limits are soft, each with one slack variable that is penalized heavily, so the QP
%   stays feasible when the truck starts outside a limit. Steering limits are hard.
properties = truck.model.vehicleProperties(parameters);
controller.rate_Hz = parameters.mpc.rate_Hz;
controller.memory = struct('speed', nan, 'prediction', [], 'command', 0);
controller.step = @step;

    function [command, memory, info] = step(~, state, ~, memory)
        speed = parameters.scenario.speed_mps;
        if memory.speed ~= speed
            memory.prediction = predictionMatrices(speed, properties, parameters);
            memory.speed = speed;
        end
        initialState = [state(2);
            state(3);
            state(4);
            state(5);
            state(6);
            state(7);
            state(8);
            memory.command];
        [H, f, A, b] = buildQp(memory.prediction, initialState, state(1), speed, properties, ...
            parameters);
        started = tic;
        [solution, solverInfo] = truck.control.solveQp(H, f, A, b, ...
            struct('tolerance', parameters.mpc.solverTolerance, 'maxIterations', ...
            parameters.mpc.solverMaxIterations));
        info.solveTime_s = toc(started);
        info.iterations = solverInfo.iterations;
        info.converged = solverInfo.converged;
        horizonSteps = parameters.mpc.horizonSteps;
        rates = solution(1:horizonSteps);
        trajectory = memory.prediction.free * initialState + memory.prediction.forced * rates;
        info.predictedLtr = memory.prediction.ltr * trajectory;
        info.predictedY = trajectory(1:8:end);
        info.slack = solution(horizonSteps + 1:end);
        command = trajectory(8);
        memory.command = command;
    end
end

function prediction = predictionMatrices(speed, properties, parameters)
% Stacked predictions z_k = free_k * z0 + forced_k * rates for k = 1..N, and the stacked output
% rows.
model = truck.model.linearModel(speed, properties, parameters);
lag = parameters.steer.lag_s;
A = [model.A, zeros(7, 1); zeros(1, 8)];
A(7, :) = [0, 0, 0, 0, 0, 0, -1 / lag, 1 / lag];
B = [zeros(7, 1); 1];
step = 1 / parameters.mpc.rate_Hz;
[Ad, Bd] = truck.model.discretize(A, B, step);
horizonSteps = parameters.mpc.horizonSteps;
stateCount = size(Ad, 1);
free = zeros(stateCount * horizonSteps, stateCount);
forced = zeros(stateCount * horizonSteps, horizonSteps);
power = eye(stateCount);
for stage = 1:horizonSteps
    power = Ad * power;
    free((stage - 1) * stateCount + (1:stateCount), :) = power;
    for move = 1:stage
        forced((stage - 1) * stateCount + (1:stateCount), move) = Ad^(stage - move) * Bd;
    end
end
select = @(row) kron(eye(horizonSteps), row);
prediction.free = free;
prediction.forced = forced;
prediction.lateral = select([1, 0, 0, 0, 0, 0, 0, 0]);
prediction.heading = select([0, 1, 0, 0, 0, 0, 0, 0]);
prediction.yawRate = select([0, 0, 0, 1, 0, 0, 0, 0]);
prediction.steer = select([0, 0, 0, 0, 0, 0, 1, 0]);
prediction.command = select([0, 0, 0, 0, 0, 0, 0, 1]);
prediction.steerRate = select([0, 0, 0, 0, 0, 0, -1, 1] / lag);
prediction.ltr = select([model.ltr, 0]);
prediction.slipFront = select([0, 0, 1 / speed, properties.a / speed, 0, 0, -1, 0]);
prediction.slipRear = select([0, 0, 1 / speed, -properties.b / speed, 0, 0, 0, 0]);
prediction.step = step;
end

function [H, f, A, b] = buildQp(prediction, initialState, lateralPosition, speed, properties, ...
    parameters)
horizonSteps = parameters.mpc.horizonSteps;
road = truck.sim.scene(parameters);
mpc = parameters.mpc;
free = prediction.free * initialState;
forced = prediction.forced;
H = 2 * mpc.steerRateWeight * eye(horizonSteps);
f = zeros(horizonSteps, 1);
terms = {prediction.lateral, road.targetLane, mpc.lateralWeight_pm2;
    prediction.heading, 0, mpc.headingWeight_prad2;
    prediction.yawRate, 0, mpc.yawRateWeight; prediction.ltr, 0, mpc.ltrWeight; ...
        prediction.steer, 0, mpc.steerWeight_prad2};
for termIndex = 1:size(terms, 1)
    [row, target, weight] = terms{termIndex, :};
    effect = row * forced;
    H = H + 2 * weight * (effect' * effect);
    f = f + 2 * weight * effect' * (row * free - target);
end
slackCount = 4;
H = blkdiag(H, 2 * mpc.slackQuadraticWeight * eye(slackCount));
f = [f; mpc.slackLinearWeight * ones(slackCount, 1)];

rows = {};
limits = {};
    function add(effect, offset, limit, slackIndex)
        % Adds G*rates + offset <= limit, relaxed by slack number slackIndex when it is nonzero.
        relax = zeros(size(effect, 1), slackCount);
        if slackIndex
            relax(:, slackIndex) = -1;
        end
        rows{end + 1} = [effect, relax];
        limits{end + 1} = limit - offset;
    end
identity = eye(horizonSteps);
add(identity, 0, parameters.steer.maxRate_radps * ones(horizonSteps, 1), 0);
add(-identity, 0, parameters.steer.maxRate_radps * ones(horizonSteps, 1), 0);
for limited = {prediction.command, parameters.steer.maxAngle_rad;
    prediction.steerRate, parameters.steer.maxRate_radps}'
    [row, limit] = limited{:};
    add(row * forced, row * free, limit * ones(horizonSteps, 1), 0);
    add(-row * forced, -row * free, limit * ones(horizonSteps, 1), 0);
end
for slip = {prediction.slipFront, prediction.slipRear}
    add(slip{1} * forced, slip{1} * free, mpc.slipLimit_rad * ones(horizonSteps, 1), 4);
    add(-slip{1} * forced, -slip{1} * free, mpc.slipLimit_rad * ones(horizonSteps, 1), 4);
end
ltr = prediction.ltr;
add(ltr * forced, ltr * free, mpc.ltrLimit * ones(horizonSteps, 1), 1);
add(-ltr * forced, -ltr * free, mpc.ltrLimit * ones(horizonSteps, 1), 1);
lateral = prediction.lateral;
heading = prediction.heading;
for station = [properties.halfLength(1), -properties.halfLength(2)]
    side = lateral + station * heading;
    add(side * forced, side * free, ...
        (road.leftEdge - parameters.road.edgeMargin_m - properties.halfWidth) * ...
        ones(horizonSteps, 1), 2);
    add(-side * forced, -side * free, ...
        -(road.rightEdge + parameters.road.edgeMargin_m + properties.halfWidth) * ...
        ones(horizonSteps, 1), 2);
end
position = lateralPosition + speed * prediction.step * (1:horizonSteps)';
for k = 1:horizonSteps
    first = max(-properties.halfLength(2), road.obstacleStart - position(k));
    last = min(properties.halfLength(1), road.obstacleEnd - position(k));
    if first > last
        continue
    end
    for station = [first, last]
        side = lateral(k, :) + station * heading(k, :);
        add(-side * forced, -side * free, ...
            -(road.obstacleLeftSide + parameters.scenario.clearance_m + properties.halfWidth), 3);
    end
end
rows{end + 1} = [zeros(slackCount, horizonSteps), -eye(slackCount)];
limits{end + 1} = zeros(slackCount, 1);
A = vertcat(rows{:});
b = vertcat(limits{:});
end
