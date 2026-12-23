function stiffness = corneringStiffness(load, nominalLoad, p)
%CORNERINGSTIFFNESS Cornering stiffness (N/rad) of one wheel position at vertical load(s) load, for the
%   positions whose static load is nominalLoad. Each column is an axle, [front, rear].
stiffness = p.tire.loadStiffness_prad .* nominalLoad .* sin(2 * atan(max(load, 0) ./ (p.tire.loadShape * nominalLoad)));
end
