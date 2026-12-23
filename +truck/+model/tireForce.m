function force = tireForce(slip, load, nominalLoad, parameters)
%TIREFORCE Lateral force (N) of a wheel position from the Magic Formula, for slip angle slip (rad,
%   positive when the wheel moves to the left of where it points) and vertical load (N). A lifted
%   wheel gives no force.
peak = parameters.tire.friction * max(load, 0);
shape = parameters.tire.shapeFactor;
curvature = parameters.tire.curvatureFactor;
stiffnessFactor = truck.model.corneringStiffness(load, nominalLoad, parameters) ./ ...
    max(shape * peak, eps);
scaledSlip = stiffnessFactor .* slip;
force = -peak .* sin(shape * atan(scaledSlip - curvature * (scaledSlip - atan(scaledSlip))));
end
