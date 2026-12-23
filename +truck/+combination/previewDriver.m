function controller = previewDriver(parameters, previewTime)
%PREVIEWDRIVER The box truck's single-point preview driver on the tractor: it steers onto the arc
%   that would bring the point previewTime seconds ahead to the left lane's center, with the
%   steering per unit of path curvature taken from the combination's own steady-turn response.
speed = parameters.scenario.speed_mps;
road = truck.combination.scene(parameters);
model = truck.combination.linearModel(speed, parameters);
moving = ~ismember(model.states, {'Y', 'heading', 'steer'});
steady = -model.A(moving, moving) \ model.A(moving, strcmp(model.states, 'steer'));
names = model.states(moving);
steerPerCurvature = speed / steady(strcmp(names, 'tractorYawRate'));
gain = 2 * steerPerCurvature / (speed * previewTime)^2;
controller.rate_Hz = parameters.driver.rate_Hz;
controller.memory = [];
controller.step = @step;

    function [command, memory, info] = step(~, state, ~, memory)
        ahead = state(2) + previewTime * (state(8) * sin(state(3)) + state(9) * cos(state(3)));
        command = struct('steer', gain * (road.targetLane - ahead), 'brake', 0);
        info = [];
    end
end
