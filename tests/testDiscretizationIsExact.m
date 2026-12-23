function testDiscretizationIsExact()
%The zero-order-hold model the MPC predicts with matches a fine numerical integration of the continuous
%model under a constant input over one control period.
p = truck.defaultParameters();
q = truck.model.vehicleProperties(p);
model = truck.model.linearModel(p.scenario.speed_mps, q, p);
step = 1 / p.mpc.rate_Hz;
[Ad, Bd] = truck.model.discretize(model.A, model.B, step);
z0 = [0.3; 0.02; -0.1; 0.05; 0.01; -0.02; 0.03];
input = 0.2;
z = z0;
substeps = 2000;
h = step / substeps;
for k = 1:substeps
    k1 = model.A * z + model.B * input;
    k2 = model.A * (z + h / 2 * k1) + model.B * input;
    k3 = model.A * (z + h / 2 * k2) + model.B * input;
    k4 = model.A * (z + h * k3) + model.B * input;
    z = z + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
end
assert(norm(Ad * z0 + Bd * input - z) < 1e-10, 'discrete model differs from the continuous one');
end
