function testLinearModelMatchesPlantForSmallSteering()
%Driven by the plant's own road-wheel angle, the MPC's linear model reproduces the plant's lateral
%position, heading and load transfer ratio through a small left-right steering pulse within 5% of
%each signal's peak. The model leaves out the tires' relaxation lag, so the plant's relaxation
%length is shortened to 0.1 m here. That isolates the equations. At the default 0.6 m the load
%transfer ratio differs by about 10% of its peak in this pulse, which the page reports.
parameters = truck.defaultParameters();
parameters.tire.relaxationLength_m = 0.1;
properties = truck.model.vehicleProperties(parameters);
speed = parameters.scenario.speed_mps;
amplitude = 0.01;
pulse = @(time) amplitude * ((time < 0.6) - (time >= 0.6 & time < 1.2));
controller = struct('rate_Hz', parameters.driver.rate_Hz, 'memory', [], 'step', ...
    @(time, ~, ~, memory) deal(pulse(time), memory, []));
run = truck.sim.simulate(parameters, controller, 3, speed);
model = truck.model.linearModel(speed, properties, parameters);
state = zeros(7, 1);
step = run.time(2) - run.time(1);
predicted = zeros(numel(run.time), 3);
for timeIndex = 1:numel(run.time)
    state(7) = run.steer(timeIndex);
    predicted(timeIndex, :) = [state(1), state(2), model.ltr * state];
    state = expm(model.A * step) * state;
end
simulated = [run.Y, run.heading, run.ltr];
relativeError = max(abs(predicted - simulated)) ./ max(abs(simulated));
assert(all(relativeError < 0.05), 'linear model differs from the plant by %s of peak', ...
    mat2str(relativeError, 3));
end
