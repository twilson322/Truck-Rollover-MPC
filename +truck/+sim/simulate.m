function run = simulate(parameters, controller, duration, speed)
%SIMULATE Closed-loop run of the truck from straight driving in the right lane at speed (m/s).
%   controller.rate_Hz sets how often controller.step(time, state, out, memory) is called. It
%   returns [steerCommand, memory, info], and the command is held between calls. The plant is
%   integrated with fourth-order Runge-Kutta at parameters.sim.step_s. The run stops early when
%   every inner wheel has lifted (|LTR| reaches 1), because the model does not cover the vehicle
%   tipping over after that.
properties = truck.model.vehicleProperties(parameters);
step = parameters.sim.step_s;
stepsPerControl = round(1 / (controller.rate_Hz * step));
stepsPerLog = round(1 / (parameters.sim.log_Hz * step));
stepCount = round(duration / step);
logCount = floor(stepCount / stepsPerLog) + 1;
controlCount = floor(stepCount / stepsPerControl) + 1;

state = zeros(10, 1);
memory = controller.memory;
command = 0;
names = {'time', 'X', 'Y', 'heading', 'lateralVelocity', 'yawRate', 'roll', 'steer', ...
    'steerCommand', 'ltr', 'lateralAcceleration'};
for nameIndex = 1:numel(names)
    run.(names{nameIndex}) = nan(logCount, 1);
end
run.axleLtr = nan(logCount, 2);
run.controlTime = nan(controlCount, 1);
run.info = cell(controlCount, 1);
run.wheelsLifted = false;
run.liftTime_s = nan;
run.firstAxleLiftTime_s = nan;
run.firstAxleLifted = 0;

logged = 0;
controlled = 0;
for k = 0:stepCount
    [~, out] = truck.model.plantDerivative(state, command, speed, properties, parameters);
    if mod(k, stepsPerControl) == 0
        [command, memory, info] = controller.step(k * step, state, out, memory);
        controlled = controlled + 1;
        run.controlTime(controlled) = k * step;
        run.info{controlled} = info;
    end
    if mod(k, stepsPerLog) == 0
        logged = logged + 1;
        values = {k * step, state(1), state(2), state(3), state(4), state(5), state(6), ...
            state(8), command, out.ltr, out.lateralAcceleration};
        for n = 1:numel(names)
            run.(names{n})(logged) = values{n};
        end
        run.axleLtr(logged, :) = out.axleLtr;
    end
    if isnan(run.firstAxleLiftTime_s) && any(abs(out.axleLtr) >= 1)
        run.firstAxleLiftTime_s = k * step;
        [~, run.firstAxleLifted] = max(abs(out.axleLtr));
    end
    if abs(out.ltr) >= 1
        run.wheelsLifted = true;
        run.liftTime_s = k * step;
        break
    end
    if k == stepCount
        break
    end
    k1 = truck.model.plantDerivative(state, command, speed, properties, parameters);
    k2 = truck.model.plantDerivative(state + step / 2 * k1, command, speed, properties, parameters);
    k3 = truck.model.plantDerivative(state + step / 2 * k2, command, speed, properties, parameters);
    k4 = truck.model.plantDerivative(state + step * k3, command, speed, properties, parameters);
    state = state + step / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
end
for n = 1:numel(names)
    run.(names{n}) = run.(names{n})(1:logged);
end
run.axleLtr = run.axleLtr(1:logged, :);
run.controlTime = run.controlTime(1:controlled);
run.info = run.info(1:controlled);
run.speed = speed;
end
