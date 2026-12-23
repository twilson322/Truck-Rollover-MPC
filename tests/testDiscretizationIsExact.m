function testDiscretizationIsExact()
%The zero-order-hold model the MPC predicts with matches a fine numerical integration of the
%continuous model under a constant input over one control period.
parameters = truck.defaultParameters();
properties = truck.model.vehicleProperties(parameters);
model = truck.model.linearModel(parameters.scenario.speed_mps, properties, parameters);
step = 1 / parameters.mpc.rate_Hz;
[Ad, Bd] = truck.model.discretize(model.A, model.B, step);
initialState = [0.3; 0.02; -0.1; 0.05; 0.01; -0.02; 0.03];
input = 0.2;
state = initialState;
substeps = 2000;
substep = step / substeps;
for substepIndex = 1:substeps
    k1 = model.A * state + model.B * input;
    k2 = model.A * (state + substep / 2 * k1) + model.B * input;
    k3 = model.A * (state + substep / 2 * k2) + model.B * input;
    k4 = model.A * (state + substep * k3) + model.B * input;
    state = state + substep / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
end
assert(norm(Ad * initialState + Bd * input - state) < 1e-10, ...
    'discrete model differs from the continuous one');
end
