function force = tireForce(slip, load, nominalLoad, p)
%TIREFORCE Lateral force (N) of a wheel position from the Magic Formula, for slip angle slip (rad, positive
%   when the wheel moves to the left of where it points) and vertical load (N). A lifted wheel gives no force.
peak = p.tire.friction * max(load, 0);
shape = p.tire.shapeFactor;
curvature = p.tire.curvatureFactor;
stiffnessFactor = truck.model.corneringStiffness(load, nominalLoad, p) ./ max(shape * peak, eps);
x = stiffnessFactor .* slip;
force = -peak .* sin(shape * atan(x - curvature * (x - atan(x))));
end
