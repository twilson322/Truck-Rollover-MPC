function controller = mpcController(p)
%MPCCONTROLLER Linear time-varying MPC for the swerve. Every step it relinearizes the yaw-roll model at the
%   current speed, predicts p.mpc.horizonSteps steps, and solves a QP over the steering rates for:
%     - reaching the left lane's center with small heading, yaw rate, steering and steering rate,
%     - |LTR| below p.mpc.ltrLimit, with LTR predicted from the model's own states,
%     - every corner of the truck on the road, and its right side clear of the stopped car while alongside,
%     - each axle's slip angle inside the range where the model's linear tires hold,
%     - steering angle and rate inside the actuator's limits.
%   The model adds the steering actuator's lag to the yaw-roll model: the MPC commands the steering angle
%   through its rate, and the road wheels follow with a first-order lag. The LTR, slip, road and obstacle
%   limits are soft, each with one slack variable that is penalized heavily, so the QP stays feasible when
%   the truck starts outside a limit. Steering limits are hard.
q = truck.model.vehicleProperties(p);
controller.rate_Hz = p.mpc.rate_Hz;
controller.memory = struct('speed', nan, 'prediction', [], 'command', 0);
controller.step = @step;

    function [command, memory, info] = step(~, state, ~, memory)
        speed = p.scenario.speed_mps;
        if memory.speed ~= speed
            memory.prediction = predictionMatrices(speed, q, p);
            memory.speed = speed;
        end
        z0 = [state(2); state(3); state(4); state(5); state(6); state(7); state(8); memory.command];
        [H, f, A, b] = buildQp(memory.prediction, z0, state(1), speed, q, p);
        started = tic;
        [solution, solverInfo] = truck.control.solveQp(H, f, A, b, struct('tolerance', p.mpc.solverTolerance, 'maxIterations', p.mpc.solverMaxIterations));
        info.solveTime_s = toc(started);
        info.iterations = solverInfo.iterations;
        info.converged = solverInfo.converged;
        N = p.mpc.horizonSteps;
        rates = solution(1:N);
        trajectory = memory.prediction.free * z0 + memory.prediction.forced * rates;
        info.predictedLtr = memory.prediction.ltr * trajectory;
        info.predictedY = trajectory(1:8:end);
        info.slack = solution(N + 1:end);
        command = trajectory(8);
        memory.command = command;
    end
end

function prediction = predictionMatrices(speed, q, p)
% Stacked predictions z_k = free_k * z0 + forced_k * rates for k = 1..N, and the stacked output rows.
model = truck.model.linearModel(speed, q, p);
lag = p.steer.lag_s;
A = [model.A, zeros(7, 1); zeros(1, 8)];
A(7, :) = [0, 0, 0, 0, 0, 0, -1 / lag, 1 / lag];
B = [zeros(7, 1); 1];
step = 1 / p.mpc.rate_Hz;
[Ad, Bd] = truck.model.discretize(A, B, step);
N = p.mpc.horizonSteps;
n = size(Ad, 1);
free = zeros(n * N, n);
forced = zeros(n * N, N);
power = eye(n);
for k = 1:N
    power = Ad * power;
    free((k - 1) * n + (1:n), :) = power;
    for j = 1:k
        forced((k - 1) * n + (1:n), j) = Ad^(k - j) * Bd;
    end
end
select = @(row) kron(eye(N), row);
prediction.free = free;
prediction.forced = forced;
prediction.lateral = select([1, 0, 0, 0, 0, 0, 0, 0]);
prediction.heading = select([0, 1, 0, 0, 0, 0, 0, 0]);
prediction.yawRate = select([0, 0, 0, 1, 0, 0, 0, 0]);
prediction.steer = select([0, 0, 0, 0, 0, 0, 1, 0]);
prediction.command = select([0, 0, 0, 0, 0, 0, 0, 1]);
prediction.steerRate = select([0, 0, 0, 0, 0, 0, -1, 1] / lag);
prediction.ltr = select([model.ltr, 0]);
prediction.slipFront = select([0, 0, 1 / speed, q.a / speed, 0, 0, -1, 0]);
prediction.slipRear = select([0, 0, 1 / speed, -q.b / speed, 0, 0, 0, 0]);
prediction.step = step;
end

function [H, f, A, b] = buildQp(prediction, z0, x0, speed, q, p)
N = p.mpc.horizonSteps;
s = truck.sim.scene(p);
m = p.mpc;
free = prediction.free * z0;
forced = prediction.forced;
H = 2 * m.steerRateWeight * eye(N);
f = zeros(N, 1);
terms = {prediction.lateral, s.targetLane, m.lateralWeight_pm2; prediction.heading, 0, m.headingWeight_prad2;
    prediction.yawRate, 0, m.yawRateWeight; prediction.ltr, 0, m.ltrWeight; prediction.steer, 0, m.steerWeight_prad2};
for k = 1:size(terms, 1)
    [row, target, weight] = terms{k, :};
    G = row * forced;
    H = H + 2 * weight * (G' * G);
    f = f + 2 * weight * G' * (row * free - target);
end
slackCount = 4;
H = blkdiag(H, 2 * m.slackQuadraticWeight * eye(slackCount));
f = [f; m.slackLinearWeight * ones(slackCount, 1)];

rows = {};
limits = {};
    function add(G, offset, limit, slackIndex)
        % Adds G*rates + offset <= limit, relaxed by slack number slackIndex when it is nonzero.
        relax = zeros(size(G, 1), slackCount);
        if slackIndex
            relax(:, slackIndex) = -1;
        end
        rows{end + 1} = [G, relax];
        limits{end + 1} = limit - offset;
    end
identity = eye(N);
add(identity, 0, p.steer.maxRate_radps * ones(N, 1), 0);
add(-identity, 0, p.steer.maxRate_radps * ones(N, 1), 0);
for limited = {prediction.command, p.steer.maxAngle_rad; prediction.steerRate, p.steer.maxRate_radps}'
    [row, limit] = limited{:};
    add(row * forced, row * free, limit * ones(N, 1), 0);
    add(-row * forced, -row * free, limit * ones(N, 1), 0);
end
for slip = {prediction.slipFront, prediction.slipRear}
    add(slip{1} * forced, slip{1} * free, m.slipLimit_rad * ones(N, 1), 4);
    add(-slip{1} * forced, -slip{1} * free, m.slipLimit_rad * ones(N, 1), 4);
end
ltr = prediction.ltr;
add(ltr * forced, ltr * free, m.ltrLimit * ones(N, 1), 1);
add(-ltr * forced, -ltr * free, m.ltrLimit * ones(N, 1), 1);
lateral = prediction.lateral;
heading = prediction.heading;
for station = [q.halfLength(1), -q.halfLength(2)]
    side = lateral + station * heading;
    add(side * forced, side * free, (s.leftEdge - p.road.edgeMargin_m - q.halfWidth) * ones(N, 1), 2);
    add(-side * forced, -side * free, -(s.rightEdge + p.road.edgeMargin_m + q.halfWidth) * ones(N, 1), 2);
end
position = x0 + speed * prediction.step * (1:N)';
for k = 1:N
    first = max(-q.halfLength(2), s.obstacleStart - position(k));
    last = min(q.halfLength(1), s.obstacleEnd - position(k));
    if first > last
        continue
    end
    for station = [first, last]
        side = lateral(k, :) + station * heading(k, :);
        add(-side * forced, -side * free, -(s.obstacleLeftSide + p.scenario.clearance_m + q.halfWidth), 3);
    end
end
rows{end + 1} = [zeros(slackCount, N), -eye(slackCount)];
limits{end + 1} = zeros(slackCount, 1);
A = vertcat(rows{:});
b = vertcat(limits{:});
end
