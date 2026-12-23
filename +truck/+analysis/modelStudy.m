function study = modelStudy(p)
%MODELSTUDY How closely the MPC's linear model follows the plant through a small left-right steering pulse,
%   driven by the plant's own road-wheel angle, with the tires' relaxation length at its default and
%   shortened to 0.1 m. The model leaves relaxation out, so the shortened case isolates its equations.
%   Errors are the largest difference in lateral position, heading and LTR, as a share of each signal's peak.
study.parameters = p;
study.relaxationLength_m = [p.tire.relaxationLength_m, 0.1];
study.amplitude_rad = 0.01;
study.pulse_s = 0.6;
study.relativeError = zeros(2, 3);
study.peakLtr = zeros(2, 1);
for k = 1:2
    p.tire.relaxationLength_m = study.relaxationLength_m(k);
    q = truck.model.vehicleProperties(p);
    speed = p.scenario.speed_mps;
    pulse = @(time) study.amplitude_rad * ((time < study.pulse_s) - (time >= study.pulse_s & time < 2 * study.pulse_s));
    controller = struct('rate_Hz', p.driver.rate_Hz, 'memory', [], 'step', @(time, ~, ~, memory) deal(pulse(time), memory, []));
    run = truck.sim.simulate(p, controller, 3, speed);
    model = truck.model.linearModel(speed, q, p);
    transition = expm(model.A * (run.time(2) - run.time(1)));
    z = zeros(7, 1);
    predicted = zeros(numel(run.time), 3);
    for n = 1:numel(run.time)
        z(7) = run.steer(n);
        predicted(n, :) = [z(1), z(2), model.ltr * z];
        z = transition * z;
    end
    simulated = [run.Y, run.heading, run.ltr];
    study.relativeError(k, :) = max(abs(predicted - simulated)) ./ max(abs(simulated));
    study.peakLtr(k) = max(abs(run.ltr));
end
end
