function controller = mpcController(parameters, modelParameters, scene)
%MPCCONTROLLER Steering MPC for the tractor and semitrailer, with the same QP form as the box
%   truck's: it chooses steering rates over the horizon to bring both units into the left lane while
%   the predicted load transfer of the drive and trailer axles, every axle's slip angle, the road
%   edges and the stopped car stay inside their limits. Those limits are soft with heavy penalties,
%   and steering limits are hard. modelParameters describe the vehicle the MPC believes it drives.
%   They can be a function of the simulation state, function(time, state, out), so an estimator can
%   correct them while driving.
if nargin < 2 || isempty(modelParameters)
    modelParameters = parameters;
end
if nargin < 3
    scene = truck.combination.scene(parameters);
end
if isstruct(modelParameters)
    modelParameters = @(varargin) deal(modelParameters);
end
controller.rate_Hz = parameters.mpc.rate_Hz;
controller.memory = struct('prediction', [], 'parameters', [], 'command', 0);
controller.step = @step;

    function [command, memory, info] = step(time, state, out, memory)
        believed = modelParameters(time, state, out);
        if isempty(memory.prediction) || ~isequal(believed.combination, memory.parameters)
            memory.prediction = predictionMatrices(parameters.scenario.speed_mps, believed);
            memory.parameters = believed.combination;
        end
        prediction = memory.prediction;
        initialState = [state(prediction.keep); memory.command];
        [H, f, A, b] = buildQp(prediction, initialState, state(1), scene, parameters);
        [solution, solver] = truck.control.solveQp(H, f, A, b, ...
            struct('tolerance', parameters.mpc.solverTolerance, 'maxIterations', ...
            parameters.mpc.solverMaxIterations));
        rates = solution(1:parameters.mpc.horizonSteps);
        trajectory = prediction.free * initialState + prediction.forced * rates;
        info.converged = solver.converged;
        info.iterations = solver.iterations;
        info.predictedLtr = prediction.ltr * trajectory;
        info.slack = solution(parameters.mpc.horizonSteps + 1:end);
        memory.command = trajectory(numel(initialState));
        command = struct('steer', memory.command, 'brake', 0);
    end
end

function prediction = predictionMatrices(speed, parameters)
combination = parameters.combination;
model = truck.combination.linearModel(speed, parameters);
stateCount = numel(model.keep) + 1;
A = [model.A, model.B; zeros(1, stateCount)];
B = [zeros(stateCount - 1, 1); 1];
step = 1 / parameters.mpc.rate_Hz;
[Ad, Bd] = truck.model.discretize(A, B, step);
horizonSteps = parameters.mpc.horizonSteps;
free = zeros(stateCount * horizonSteps, stateCount);
forced = zeros(stateCount * horizonSteps, horizonSteps);
power = eye(stateCount);
impulse = zeros(stateCount, horizonSteps);
impulse(:, 1) = Bd;
for stage = 2:horizonSteps
    impulse(:, stage) = Ad * impulse(:, stage - 1);
end
for stage = 1:horizonSteps
    rows = (stage - 1) * stateCount + (1:stateCount);
    power = Ad * power;
    free(rows, :) = power;
    forced(rows, 1:stage) = impulse(:, stage:-1:1);
end
state = @(name) [double(strcmp(model.states, name)), 0];
select = @(row) kron(eye(horizonSteps), row);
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
prediction.hitch = select(state('Y') - combination.hitch_m * state('heading'));
prediction.trailerAxle = select(state('Y') - combination.hitch_m * state('heading') - ...
    combination.hitchToTrailerAxle_m * trailerHeading);
prediction.yawRate = select(state('trailerYawRate'));
prediction.steer = select(state('steer'));
prediction.command = select([zeros(1, stateCount - 1), 1]);
prediction.steerRate = (prediction.command - prediction.steer) / parameters.steer.lag_s;
prediction.ltr = select([model.ltr, 0]);
for axle = 1:3
    prediction.slip{axle} = select([model.slip(axle, :), 0]);
end
end

function [H, f, A, b] = buildQp(prediction, initialState, lateralPosition, road, parameters)
horizonSteps = parameters.mpc.horizonSteps;
combination = parameters.combination;
mpc = parameters.mpc;
free = prediction.free * initialState;
forced = prediction.forced;
slackCount = 4;
H = 2 * mpc.steerRateWeight * eye(horizonSteps);
f = zeros(horizonSteps, 1);
terms = {prediction.lateral, road.targetLane, mpc.lateralWeight_pm2; prediction.trailerAxle, ...
    road.targetLane, mpc.lateralWeight_pm2; ...
    prediction.heading, 0, mpc.headingWeight_prad2; prediction.yawRate, 0, mpc.yawRateWeight; ...
        prediction.ltr, 0, mpc.ltrWeight; prediction.steer, 0, mpc.steerWeight_prad2};
for termIndex = 1:size(terms, 1)
    [row, target, weight] = terms{termIndex, :};
    effect = row * forced;
    H = H + 2 * weight * (effect' * effect);
    f = f + 2 * weight * effect' * (row * free - target);
end
H = blkdiag(H, 2 * mpc.slackQuadraticWeight * eye(slackCount));
f = [f; mpc.slackLinearWeight * ones(slackCount, 1)];

rows = {};
limits = {};
    function add(row, limit, slackIndex)
        % row * trajectory <= limit, relaxed by slack number slackIndex when it is nonzero.
        effect = row * forced;
        relax = zeros(size(effect, 1), slackCount);
        if slackIndex
            relax(:, slackIndex) = -1;
        end
        rows{end + 1} = [effect, relax];
        limits{end + 1} = limit - row * free;
    end
rows{1} = [eye(horizonSteps), zeros(horizonSteps, slackCount);
    -eye(horizonSteps), zeros(horizonSteps, slackCount)];
limits{1} = parameters.steer.maxRate_radps * ones(2 * horizonSteps, 1);
for sign = [1, -1]
    add(sign * prediction.command, parameters.steer.maxAngle_rad * ones(horizonSteps, 1), 0);
    add(sign * prediction.steerRate, parameters.steer.maxRate_radps * ones(horizonSteps, 1), 0);
    add(sign * prediction.ltr, mpc.ltrLimit * ones(horizonSteps, 1), 1);
    for axle = 1:3
        add(sign * prediction.slip{axle}, mpc.slipLimit_rad * ones(horizonSteps, 1), 4);
    end
end
halfWidth = combination.bodyWidth_m / 2;
% Each unit is a body along x from its base point: the tractor from its center of mass, the trailer
% from the hitch.
units = {prediction.lateral, prediction.heading, 0, -combination.hitch_m, ...
    combination.steerAxle_m + combination.frontOverhang_m; ...
    prediction.hitch, prediction.trailerHeading, -combination.hitch_m, ...
        -combination.trailerRear_m, 0.5};
for unit = 1:2
    [base, heading, baseX, rear, front] = units{unit, :};
    for station = [rear, front]
        side = base + station * heading;
        add(side, (road.leftEdge - parameters.road.edgeMargin_m - halfWidth) * ...
            ones(horizonSteps, 1), 2);
        add(-side, -(road.rightEdge + parameters.road.edgeMargin_m + halfWidth) * ...
            ones(horizonSteps, 1), 2);
    end
    position = lateralPosition + baseX + prediction.speed * prediction.step * (1:horizonSteps)';
    first = max(rear, road.obstacleStart - position);
    last = min(front, road.obstacleEnd - position);
    beside = find(first <= last);
    for station = {first, last}
        side = base(beside, :) + station{1}(beside) .* heading(beside, :);
        add(-side, -(road.obstacleLeftSide + parameters.scenario.clearance_m + halfWidth) * ...
            ones(numel(beside), 1), 3);
    end
end
rows{end + 1} = [zeros(slackCount, horizonSteps), -eye(slackCount)];
limits{end + 1} = zeros(slackCount, 1);
A = full(vertcat(rows{:}));
b = full(vertcat(limits{:}));
end
