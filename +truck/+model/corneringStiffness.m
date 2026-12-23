function stiffness = corneringStiffness(load, nominalLoad, parameters)
%CORNERINGSTIFFNESS Cornering stiffness (N/rad) of one wheel position at vertical load(s) load, for
%   the positions whose static load is nominalLoad. Each column is an axle, [front, rear].
stiffness = parameters.tire.loadStiffness_prad .* nominalLoad .* ...
    sin(2 * atan(max(load, 0) ./ (parameters.tire.loadShape * nominalLoad)));
end
