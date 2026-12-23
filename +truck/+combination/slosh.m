function model = slosh(fill, parameters)
%SLOSH A pendulum that stands for the liquid in a round tank filled to a share fill of its volume.
%   In a steady turn the surface tilts and the liquid turns about the tank's center, so the pendulum
%   hangs from there and reaches down to the liquid's center of mass. Its swing inertia is set so
%   that it moves at the frequency of the first side-to-side sloshing mode. That comes from a Ritz
%   solution of the potential flow: frequency^2 * radius / g is the smallest ratio of the flow's
%   kinetic energy to the integral of its potential squared over the surface, over harmonic
%   polynomials that are odd from side to side.
% Angle from the bottom of the tank to where the surface meets the wall, in a tank of radius 1.
wet = fzero(@(halfAngle) (halfAngle - sin(halfAngle) * cos(halfAngle)) / pi - fill, ...
    [1e-3, pi - 1e-3]);
surface = -cos(wet);
area = wet - sin(wet) * cos(wet);
order = 1:12;
% The real part of (y + iz)^n is odd in y for odd n, and the imaginary part for even n.
turn = ones(size(order));
turn(mod(order, 2) == 0) = -1i;

[node, weight] = gaussPoints(60);
kinetic = zeros(numel(order));
for angle = (node' + 1) / 2 * wet
    % Strips of constant height, spaced by the angle at which they meet the wall.
    half = sin(angle);
    slope = turn .* order .* (half * node - 1i * cos(angle)).^(order - 1);
    flow = [real(slope); -imag(slope)];
    stripWeight = weight(abs((node + 1) / 2 * wet - angle) < 1e-12) / 2 * wet * sin(angle);
    kinetic = kinetic + stripWeight * half * (flow' * ([weight; weight] .* flow));
end
half = sin(wet);
potential = real(turn .* (half * node + 1i * surface).^order);
stored = half * (potential' * (weight .* potential));

% Combinations the surface integral barely sees are dropped before solving the eigenvalue problem.
[basis, strength] = eig((kinetic + kinetic') / 2);
strength = diag(strength);
kept = strength > 1e-10 * max(strength);
scaled = basis(:, kept) ./ sqrt(strength(kept)');
model.frequencyNumber = 1 / max(eig(scaled' * (stored + stored') / 2 * scaled));
model.length_m = 2 * sin(wet)^3 / (3 * area) * parameters.tank.radius_m;
model.mass_kg = parameters.tank.density_kgpm3 * area * parameters.tank.radius_m^2 * ...
    parameters.tank.length_m;
model.frequency_radps = sqrt(model.frequencyNumber * parameters.gravity_mps2 / ...
    parameters.tank.radius_m);
model.swingInertiaRatio = parameters.gravity_mps2 / model.length_m / model.frequency_radps^2;
end

function [node, weight] = gaussPoints(count)
% Gauss-Legendre points on [-1, 1] from the eigenvalues of the Jacobi matrix (Golub and Welsch).
order = 1:count - 1;
beta = order ./ sqrt(4 * order.^2 - 1);
[vectors, values] = eig(diag(beta, 1) + diag(beta, -1));
[node, index] = sort(diag(values));
weight = 2 * vectors(1, index)'.^2;
end
