function testCombinationConservesMomentum()
%TESTCOMBINATIONCONSERVESMOMENTUM On ice with no friction at all, a turning and rolling tractor, trailer
%   and liquid load keep their total linear momentum, because the hitch, springs and liquid only act
%   inside the vehicle. The model drops the product of yaw rate and roll rate, as yaw-roll models do, which
%   allows a drift of a few parts in 100,000 here.
p = truck.defaultParameters();
p = truck.combination.tankerParameters(p, 0.5, true);
p.tire.friction = 1e-9;
c = p.combination;
q = truck.combination.vehicleProperties(p);
state = zeros(31, 1);
state(4) = 0.3;
state(5:7) = [0.05; -0.08; 0.2];
state(8:14) = [20; 1.5; 0.3; -0.2; 0.1; 0.15; -0.4];
state(19:24) = 40;
input = struct('steer', 0, 'brakeTorque', zeros(6, 1), 'sideForce_N', 0, 'driveForce_N', 0);
before = momentum(state, q, c);
step = 1e-3;
f = @(x) truck.combination.derivative(x, input, q, p);
for k = 1:500
    k1 = f(state);   k2 = f(state + step / 2 * k1);   k3 = f(state + step / 2 * k2);   k4 = f(state + step * k3);
    state = state + step / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
end
after = momentum(state, q, c);
assert(norm(after(1:2) - before(1:2)) < 1e-4 * norm(before(1:2)), 'linear momentum drifted by %.2g', norm(after(1:2) - before(1:2)) / norm(before(1:2)));
end

function total = momentum(x, q, c)
% Ground-frame momentum of both units' masses, their rolled bodies and the liquid.
heading = [x(3), x(3) + x(4)];
turn = @(a) [cos(a), -sin(a); sin(a), cos(a)];
tractor = [x(8); x(9)];
hitch = x(9) - c.hitch_m * x(10) - q.hitchArm(1) * x(12);
trailer = [cos(x(4)) * x(8) + sin(x(4)) * hitch; -sin(x(4)) * x(8) + cos(x(4)) * hitch + q.hitchArm(2) * x(13) - c.hitchToTrailerCg_m * x(11)];
first = q.unitMass(1) * tractor - [0; c.sprungMass_kg(1) * q.arm(1) * x(12)];
second = q.unitMass(2) * trailer - [0; c.sprungMass_kg(2) * q.arm(2) * x(13)];
liquid = q.liquidMass * (trailer - [0; q.pivotArm * x(13) + c.liquid.length_m * cos(x(7)) * x(14)]);
total = turn(heading(1)) * first + turn(heading(2)) * (second + liquid);
end
