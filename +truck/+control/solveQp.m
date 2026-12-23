function [x, info] = solveQp(H, f, A, b, options)
%SOLVEQP Minimizes 0.5*x'*H*x + f'*x subject to A*x <= b, for symmetric positive definite H, with a
%   Mehrotra predictor-corrector primal-dual interior-point method on the dense normal equations.
%   options.tolerance bounds the scaled residuals and the duality measure. options.maxIterations caps
%   the iterations. info reports iterations, whether it converged, and the final residuals.
n = numel(f);
m = numel(b);
x = zeros(n, 1);
slack = max(b - A * x, 1);
multiplier = ones(m, 1);
scale = 1 + max([norm(f, inf), norm(b, inf), norm(H, inf)]);
info.converged = false;
for iteration = 1:options.maxIterations
    dualResidual = H * x + f + A' * multiplier;
    primalResidual = A * x + slack - b;
    gap = (slack' * multiplier) / m;
    if norm(dualResidual, inf) < options.tolerance * scale && norm(primalResidual, inf) < options.tolerance * scale && gap < options.tolerance
        info.converged = true;
        break
    end
    weight = multiplier ./ slack;
    normal = H + A' * (weight .* A);
    factor = chol((normal + normal') / 2);
    newton = @(complementarity) newtonStep(factor, A, weight, slack, multiplier, dualResidual, primalResidual, complementarity);

    [dxAffine, dsAffine, dlAffine] = newton(slack .* multiplier);
    alphaAffine = stepLength(slack, dsAffine, multiplier, dlAffine, 1);
    gapAffine = ((slack + alphaAffine * dsAffine)' * (multiplier + alphaAffine * dlAffine)) / m;
    centering = (gapAffine / gap)^3;
    [dx, ds, dl] = newton(slack .* multiplier + dsAffine .* dlAffine - centering * gap);
    alpha = stepLength(slack, ds, multiplier, dl, 0.99);
    x = x + alpha * dx;
    slack = slack + alpha * ds;
    multiplier = multiplier + alpha * dl;
end
info.iterations = iteration;
info.dualResidual = norm(H * x + f + A' * multiplier, inf);
info.primalResidual = norm(max(A * x - b, 0), inf);
info.multiplier = multiplier;
end

function [dx, ds, dl] = newtonStep(factor, A, weight, slack, multiplier, dualResidual, primalResidual, complementarity)
% Eliminating the slack and multiplier steps from the linearized KKT conditions leaves
% (H + A'*W*A) dx = -rd - A'*(W*rp - c./s), with W = diag(multiplier ./ slack).
rhs = -dualResidual - A' * (weight .* primalResidual - complementarity ./ slack);
dx = factor \ (factor' \ rhs);
dl = weight .* (A * dx + primalResidual) - complementarity ./ slack;
ds = -(complementarity + slack .* dl) ./ multiplier;
end

function alpha = stepLength(slack, ds, multiplier, dl, fraction)
% Largest step up to 1 that keeps slacks and multipliers positive, shortened by fraction.
ratios = [-slack(ds < 0) ./ ds(ds < 0); -multiplier(dl < 0) ./ dl(dl < 0)];
alpha = min([1; fraction * ratios]);
end
