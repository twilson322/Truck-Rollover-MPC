function testQpSolverMeetsOptimality()
%The interior-point QP solver meets the optimality conditions on random convex problems
%(stationarity, feasibility, complementary slackness and nonnegative multipliers) and returns the
%unconstrained minimum when no constraint is active.
options = struct('tolerance', 1e-9, 'maxIterations', 60);
generator = 7;
for trial = 1:30
    generator = mod(generator * 16807, 2147483647);
    rand('seed', generator);
    randn('seed', generator); %#ok<RAND>
    n = 15;
    m = 40;
    M = randn(n);
    H = M' * M + 0.1 * eye(n);
    f = randn(n, 1);
    A = randn(m, n);
    b = rand(m, 1);
    [x, info] = truck.control.solveQp(H, f, A, b, options);
    assert(info.converged, 'trial %d did not converge', trial);
    scale = 1 + norm(f, inf) + norm(H, inf);
    assert(info.dualResidual < 1e-6 * scale, 'trial %d: stationarity residual %.2e', trial, ...
        info.dualResidual);
    assert(info.primalResidual < 1e-8, 'trial %d: constraint violated by %.2e', trial, ...
        info.primalResidual);
    assert(all(info.multiplier >= -1e-12), 'trial %d: negative multiplier', trial);
    assert(abs(info.multiplier' * (A * x - b)) < 1e-6, 'trial %d: complementary slackness', trial);
end
H = diag([2, 3]);
f = [-4; -9];
x = truck.control.solveQp(H, f, eye(2), [10; 10], options);
assert(norm(x - [2; 3]) < 1e-8, 'unconstrained minimum not found');
end
