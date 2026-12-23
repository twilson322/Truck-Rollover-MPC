function q = vehicleProperties(p)
%VEHICLEPROPERTIES Quantities derived once from the parameters: totals, static loads, roll-axis geometry and
%   linear tire stiffness at the static loads. Axle arrays are [front, rear].
t = p.truck;
q.gravity = p.gravity_mps2;
q.sprungMass = t.sprungMass_kg;
q.unsprungMass = t.unsprungMass_kg;
q.mass = t.sprungMass_kg + sum(t.unsprungMass_kg);
q.a = t.cgToFrontAxle_m;
q.b = t.cgToRearAxle_m;
q.wheelbase = q.a + q.b;
q.track = t.trackWidth_m;
q.rollCenterHeight = t.rollCenterHeight_m;
q.unsprungHeight = t.unsprungCgHeight_m;
q.rollAxisHeight = (t.rollCenterHeight_m(1) * q.b + t.rollCenterHeight_m(2) * q.a) / q.wheelbase;
q.sprungArm = t.sprungCgHeight_m - q.rollAxisHeight;
q.cgHeight = (t.sprungMass_kg * t.sprungCgHeight_m + sum(t.unsprungMass_kg) * t.unsprungCgHeight_m) / q.mass;
q.yawInertia = t.yawInertia_kgm2;
q.rollInertiaAboutAxis = t.sprungRollInertia_kgm2 + t.sprungMass_kg * q.sprungArm^2;
q.rollStiffness = t.rollStiffness_Nmprad;
q.rollDamping = t.rollDamping_Nmsprad;
q.axleLoad = q.gravity * ([q.b, q.a] / q.wheelbase * t.sprungMass_kg + t.unsprungMass_kg);
q.wheelLoad = q.axleLoad / 2;
q.massMatrix = [q.mass, 0, -q.sprungMass * q.sprungArm; 0, q.yawInertia, 0; -q.sprungMass * q.sprungArm, 0, q.rollInertiaAboutAxis];
q.axleCorneringStiffness = 2 * truck.model.corneringStiffness(q.wheelLoad, q.wheelLoad, p);
q.halfLength = [t.cgToFrontAxle_m + t.frontOverhang_m, t.cgToRearAxle_m + t.rearOverhang_m];
q.halfWidth = t.bodyWidth_m / 2;
end
