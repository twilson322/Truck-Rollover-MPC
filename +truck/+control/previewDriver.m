function controller = previewDriver(parameters, previewTime, speed)
%PREVIEWDRIVER Single-point preview driver steering toward the left lane's center. It predicts where
%   the truck will be previewTime seconds ahead if it kept its heading and lateral velocity, and
%   steers onto the circular arc that would close that error over the same time, corrected for the
%   truck's understeer: steer = 2 * (wheelbase + K * u^2) * error / (u * previewTime)^2, with K the
%   understeer gradient. A reaction delay holds each command back by
%   parameters.driver.reactionDelay_s.
properties = truck.model.vehicleProperties(parameters);
road = truck.sim.scene(parameters);
understeer = properties.mass / properties.wheelbase * ...
    (properties.b / properties.axleCorneringStiffness(1) - ...
    properties.a / properties.axleCorneringStiffness(2));
gain = 2 * (properties.wheelbase + understeer * speed^2) / (speed * previewTime)^2;
delaySteps = round(parameters.driver.reactionDelay_s * parameters.driver.rate_Hz);
controller.rate_Hz = parameters.driver.rate_Hz;
controller.memory = zeros(delaySteps + 1, 1);
controller.step = @step;

    function [command, memory, info] = step(~, state, ~, memory)
        predicted = state(2) + previewTime * (speed * sin(state(3)) + state(4) * cos(state(3)));
        memory = [memory(2:end); gain * (road.targetLane - predicted)];
        command = memory(1);
        info = [];
    end
end
