function [Ad, Bd] = discretize(A, B, step)
%DISCRETIZE Exact zero-order-hold discretization over step seconds.
n = size(A, 1);
m = size(B, 2);
block = expm([A, B; zeros(m, n + m)] * step);
Ad = block(1:n, 1:n);
Bd = block(1:n, n + 1:end);
end
