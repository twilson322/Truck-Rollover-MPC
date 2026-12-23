function run = simulate(parameters, controller, duration, speed, disturbance)
%SIMULATE Closed-loop run of the tractor and semitrailer from straight driving at speed (m/s).
%   controller.step(time, state, out, memory) returns [command, memory, info] at controller.rate_Hz,
%   where command.steer is a road-wheel angle and command.brake a pedal position from 0 to 1.
%   disturbance(time) (optional) gives the side force on the trailer in newtons. The run ends early
%   when the drive and trailer axles' inner wheels have all lifted, when the units jackknife, or at
%   parameters.combination.endSpeed_mps.
if nargin < 5
    disturbance = @(time) 0;
end
combination = parameters.combination;
properties = truck.combination.vehicleProperties(parameters);
step = parameters.sim.step_s;
perControl = round(1 / (controller.rate_Hz * step));
perAbs = round(1 / (combination.abs.rate_Hz * step));
perLog = round(1 / (parameters.sim.log_Hz * step));
stepCount = round(duration / step);
state = zeros(31, 1);
state(8) = speed;
state(19:24) = speed / combination.wheelRadius_m;
valve = ones(6, 1);
memory = controller.memory;
command = struct('steer', 0, 'brake', 0);
fullTorque = reshape([properties.fullBrakeTorque; properties.fullBrakeTorque], 6, 1);
log = zeros(floor(stepCount / perLog) + 1, 45);
run.info = {};
[run.lifted, run.jackknifed, run.stopped] = deal(false);
logged = 0;
for k = 0:stepCount
    time = k * step;
    input.steer = command.steer;
    input.brakeTorque = zeros(6, 1);
    input.sideForce_N = disturbance(time);
    % Cruise control holds the speed until the brakes are applied.
    input.driveForce_N = (command.brake == 0) * combination.cruiseGain_Nspm * (speed - state(8));
    [~, out] = truck.combination.derivative(state, input, properties, parameters);
    if mod(k, perControl) == 0
        [command, memory, info] = controller.step(time, state, out, memory);
        run.info{end + 1} = info;
    end
    if combination.abs.enabled && mod(k, perAbs) == 0
        slip = -out.wheelSlip(:);
        change = (slip < combination.abs.applySlip) / combination.abs.applyTime_s - ...
            (slip > combination.abs.releaseSlip) / combination.abs.releaseTime_s;
        valve = max(0, min(1, valve + change / combination.abs.rate_Hz));
    end
    input.steer = command.steer;
    input.brakeTorque = command.brake * fullTorque .* valve;
    if mod(k, perLog) == 0
        logged = logged + 1;
        log(logged, :) = [time, state.', out.axleLtr, out.ltr, out.rearLtr, ...
            out.tractorLateralAcceleration, out.steerAxleLateralAcceleration, ...
            out.trailerLateralAcceleration, out.deceleration, max(-out.wheelSlip, [], 1), ...
            command.steer];
    end
    run.lifted = abs(out.rearLtr) >= 1;
    run.jackknifed = abs(state(4)) >= combination.jackknifeAngle_rad;
    run.stopped = state(8) <= combination.endSpeed_mps;
    if run.lifted || run.jackknifed || run.stopped || k == stepCount
        break
    end
    k1 = truck.combination.derivative(state, input, properties, parameters);
    k2 = truck.combination.derivative(state + step / 2 * k1, input, properties, parameters);
    k3 = truck.combination.derivative(state + step / 2 * k2, input, properties, parameters);
    k4 = truck.combination.derivative(state + step * k3, input, properties, parameters);
    state = state + step / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
    state(19:24) = max(state(19:24), 0);
end
log = log(1:logged, :);
run.time = log(:, 1);
run.state = log(:, 2:32);
run.axleLtr = log(:, 33:35);
run.ltr = log(:, 36);
run.rearLtr = log(:, 37);
run.tractorLateralAcceleration = log(:, 38);
run.steerAxleLateralAcceleration = log(:, 39);
run.trailerLateralAcceleration = log(:, 40);
run.deceleration = log(:, 41);
run.wheelSlip = log(:, 42:44);
run.steerCommand = log(:, 45);
run.endTime = time;
end
