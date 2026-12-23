function q = vehicleProperties(p)
%VEHICLEPROPERTIES Quantities of the tractor and semitrailer derived once from p.combination: unit masses, arms
%   above the roll axes, static axle loads and tire stiffness.
c = p.combination;
g = p.gravity_mps2;
q.gravity = g;
q.unitMass = [c.sprungMass_kg(1) + sum(c.unsprungMass_kg(1:2)), c.sprungMass_kg(2) + c.unsprungMass_kg(3)];
q.arm = c.sprungCgHeight_m - c.rollAxisHeight_m;
q.hitchArm = c.hitchHeight_m - c.rollAxisHeight_m;
q.pivotArm = c.liquid.pivotHeight_m - c.rollAxisHeight_m(2);
q.liquidMass = c.liquid.mass_kg;
q.trailerMass = q.unitMass(2) + q.liquidMass;
q.wheelbase = c.steerAxle_m + c.driveAxle_m;
q.trailerAxleArm = c.hitchToTrailerAxle_m - c.hitchToTrailerCg_m;
q.trailerCgHeight = (c.sprungMass_kg(2) * c.sprungCgHeight_m(2) + c.unsprungMass_kg(3) * c.unsprungCgHeight_m ...
    + q.liquidMass * (c.liquid.pivotHeight_m - c.liquid.length_m)) / q.trailerMass;
q.tractorCgHeight = (c.sprungMass_kg(1) * c.sprungCgHeight_m(1) + sum(c.unsprungMass_kg(1:2)) * c.unsprungCgHeight_m) / q.unitMass(1);
hitchLoad = q.trailerMass * g * q.trailerAxleArm / c.hitchToTrailerAxle_m;
steer = (q.unitMass(1) * g * c.driveAxle_m + hitchLoad * (c.driveAxle_m - c.hitch_m)) / q.wheelbase;
q.axleLoad = [steer, q.unitMass(1) * g + hitchLoad - steer, q.trailerMass * g - hitchLoad];
q.sprungRollInertia = c.sprungRollInertia_kgm2 + c.sprungMass_kg .* q.arm.^2;
q.fullBrakeTorque = c.fullBrakeTorqueShare * q.axleLoad / 2 * c.wheelRadius_m;
q.track = c.trackWidth_m;
q.axleX = [c.steerAxle_m, -c.driveAxle_m, -q.trailerAxleArm];
end
