function controller = mpcController(p, modelParameters, scene)
%MPCCONTROLLER Steering MPC for the tractor and semitrailer, with the same QP form as the box truck's:
%   it chooses steering rates over the horizon to bring both units into the left lane while the predicted
%   load transfer of the drive and trailer axles, every axle's slip angle, the road edges and the stopped
%   car stay inside their limits. Those limits are soft with heavy penalties, and steering limits are hard.
%   modelParameters describe the vehicle the MPC believes it drives. They can be a function of the
%   simulation state, function(time, state, out), so an estimator can correct them while driving.
if nargin < 2 || isempty(modelParameters)
    modelParameters = p;
end
if nargin < 3
    scene = truck.combination.scene(p);
end
if isstruct(modelParameters)
    modelParameters = @(varargin) deal(modelParameters);
end
controller.rate_Hz = p.mpc.rate_Hz;
controller.memory = struct('prediction', [], 'parameters', [], 'command', 0);
controller.step = @step;

    function [command, memory, info] = step(time, state, out, memory)
        believed = modelParameters(time, state, out);
        if isempty(memory.prediction) || ~isequal(believed.combination, memory.parameters)
            memory.prediction = predictionMatrices(p.scenario.speed_mps, believed);
            memory.parameters = believed.combination;
        end
        prediction = memory.prediction;
        z0 = [state(prediction.keep); memory.command];
        [H, f, A, b] = buildQp(prediction, z0, state(1), scene, p);
        [solution, solver] = truck.control.solveQp(H, f, A, b, struct('tolerance', p.mpc.solverTolerance, 'maxIterations', p.mpc.solverMaxIterations));
        rates = solution(1:p.mpc.horizonSteps);
        trajectory = prediction.free * z0 + prediction.forced * rates;
        info.converged = solver.converged;
        info.iterations = solver.iterations;
        info.predictedLtr = prediction.ltr * trajectory;
        info.slack = solution(p.mpc.horizonSteps + 1:end);
        memory.command = trajectory(numel(z0));
        command = struct('steer', memory.command, 'brake', 0);
    end
end

function prediction = predictionMatrices(speed, p)
c = p.combination;
model = truck.combination.linearModel(speed, p);
n = numel(model.keep) + 1;
A = [model.A, model.B; zeros(1, n)];
B = [zeros(n - 1, 1); 1];
step = 1 / p.mpc.rate_Hz;
[Ad, Bd] = truck.model.discretize(A, B, step);
N = p.mpc.horizonSteps;
free = zeros(n * N, n);
forced = zeros(n * N, N);
power = eye(n);
impulse = zeros(n, N);
impulse(:, 1) = Bd;
for k = 2:N
    impulse(:, k) = Ad * impulse(:, k - 1);
end
for k = 1:N
    rows = (k - 1) * n + (1:n);
    power = Ad * power;
    free(rows, :) = power;
    forced(rows, 1:k) = impulse(:, k:-1:1);
end
state = @(name) [double(strcmp(model.states, name)), 0];
select = @(row) kron(eye(N), row);
prediction.keep = model.keep;
prediction.step = step;
prediction.speed = speed;
prediction.free = free;
prediction.forced = forced;
prediction.lateral = select(state('Y'));
prediction.heading = select(state('heading'));
% Lateral position of the trailer's rear end, which has to reach the lane too.
trailerHeading = state('heading') + state('articulation');
prediction.trailerHeading = select(trailerHeading);
prediction.hitch = select(state('Y') - c.hitch_m * state('heading'));
prediction.trailerAxle = select(state('Y') - c.hitch_m * state('heading') - c.hitchToTrailerAxle_m * trailerHeading);
prediction.yawRate = select(state('trailerYawRate'));
prediction.steer = select(state('steer'));
prediction.command = select([zeros(1, n - 1), 1]);
prediction.steerRate = (prediction.command - prediction.steer) / p.steer.lag_s;
prediction.ltr = select([model.ltr, 0]);
for axle = 1:3
    prediction.slip{axle} = select([model.slip(axle, :), 0]);
end
end

function [H, f, A, b] = buildQp(prediction, z0, x0, s, p)
N = p.mpc.horizonSteps;
c = p.combination;
m = p.mpc;
free = prediction.free * z0;
forced = prediction.forced;
slackCount = 4;
H = 2 * m.steerRateWeight * eye(N);
f = zeros(N, 1);
terms = {prediction.lateral, s.targetLane, m.lateralWeight_pm2; prediction.trailerAxle, s.targetLane, m.lateralWeight_pm2; ...
    prediction.heading, 0, m.headingWeight_prad2; prediction.yawRate, 0, m.yawRateWeight; prediction.ltr, 0, m.ltrWeight; prediction.steer, 0, m.steerWeight_prad2};
for k = 1:size(terms, 1)
    [row, target, weight] = terms{k, :};
    G = row * forced;
    H = H + 2 * weight * (G' * G);
    f = f + 2 * weight * G' * (row * free - target);
end
H = blkdiag(H, 2 * m.slackQuadraticWeight * eye(slackCount));
f = [f; m.slackLinearWeight * ones(slackCount, 1)];

rows = {};
limits = {};
    function add(row, limit, slackIndex)
        % row * trajectory <= limit, relaxed by slack number slackIndex when it is nonzero.
        G = row * forced;
        relax = zeros(size(G, 1), slackCount);
        if slackIndex
            relax(:, slackIndex) = -1;
        end
        rows{end + 1} = [G, relax];
        limits{end + 1} = limit - row * free;
    end
rows{1} = [eye(N), zeros(N, slackCount); -eye(N), zeros(N, slackCount)];
limits{1} = p.steer.maxRate_radps * ones(2 * N, 1);
for sign = [1, -1]
    add(sign * prediction.command, p.steer.maxAngle_rad * ones(N, 1), 0);
    add(sign * prediction.steerRate, p.steer.maxRate_radps * ones(N, 1), 0);
    add(sign * prediction.ltr, m.ltrLimit * ones(N, 1), 1);
    for axle = 1:3
        add(sign * prediction.slip{axle}, m.slipLimit_rad * ones(N, 1), 4);
    end
end
halfWidth = c.bodyWidth_m / 2;
% Each unit is a body along x from its base point: the tractor from its center of mass, the trailer from the hitch.
units = {prediction.lateral, prediction.heading, 0, -c.hitch_m, c.steerAxle_m + c.frontOverhang_m; ...
    prediction.hitch, prediction.trailerHeading, -c.hitch_m, -c.trailerRear_m, 0.5};
for unit = 1:2
    [base, heading, baseX, rear, front] = units{unit, :};
    for station = [rear, front]
        side = base + station * heading;
        add(side, (s.leftEdge - p.road.edgeMargin_m - halfWidth) * ones(N, 1), 2);
        add(-side, -(s.rightEdge + p.road.edgeMargin_m + halfWidth) * ones(N, 1), 2);
    end
    position = x0 + baseX + prediction.speed * prediction.step * (1:N)';
    first = max(rear, s.obstacleStart - position);
    last = min(front, s.obstacleEnd - position);
    beside = find(first <= last);
    for station = {first, last}
        side = base(beside, :) + station{1}(beside) .* heading(beside, :);
        add(-side, -(s.obstacleLeftSide + p.scenario.clearance_m + halfWidth) * ones(numel(beside), 1), 3);
    end
end
rows{end + 1} = [zeros(slackCount, N), -eye(slackCount)];
limits{end + 1} = zeros(slackCount, 1);
A = full(vertcat(rows{:}));
b = full(vertcat(limits{:}));
end
