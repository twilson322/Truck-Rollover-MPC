function properties = vehicleProperties(parameters)
%VEHICLEPROPERTIES Quantities derived once from the parameters: totals, static loads, roll-axis
%   geometry and linear tire stiffness at the static loads. Axle arrays are [front, rear].
truckParameters = parameters.truck;
properties.gravity = parameters.gravity_mps2;
properties.sprungMass = truckParameters.sprungMass_kg;
properties.unsprungMass = truckParameters.unsprungMass_kg;
properties.mass = truckParameters.sprungMass_kg + sum(truckParameters.unsprungMass_kg);
properties.a = truckParameters.cgToFrontAxle_m;
properties.b = truckParameters.cgToRearAxle_m;
properties.wheelbase = properties.a + properties.b;
properties.track = truckParameters.trackWidth_m;
properties.rollCenterHeight = truckParameters.rollCenterHeight_m;
properties.unsprungHeight = truckParameters.unsprungCgHeight_m;
properties.rollAxisHeight = (truckParameters.rollCenterHeight_m(1) * properties.b + ...
    truckParameters.rollCenterHeight_m(2) * properties.a) / properties.wheelbase;
properties.sprungArm = truckParameters.sprungCgHeight_m - properties.rollAxisHeight;
properties.cgHeight = (truckParameters.sprungMass_kg * truckParameters.sprungCgHeight_m + ...
    sum(truckParameters.unsprungMass_kg) * truckParameters.unsprungCgHeight_m) / properties.mass;
properties.yawInertia = truckParameters.yawInertia_kgm2;
properties.rollInertiaAboutAxis = truckParameters.sprungRollInertia_kgm2 + ...
    truckParameters.sprungMass_kg * properties.sprungArm^2;
properties.rollStiffness = truckParameters.rollStiffness_Nmprad;
properties.rollDamping = truckParameters.rollDamping_Nmsprad;
properties.axleLoad = properties.gravity * ...
    ([properties.b, properties.a] / properties.wheelbase * truckParameters.sprungMass_kg + ...
    truckParameters.unsprungMass_kg);
properties.wheelLoad = properties.axleLoad / 2;
properties.massMatrix = [properties.mass, 0, -properties.sprungMass * properties.sprungArm;
    0, properties.yawInertia, 0;
    -properties.sprungMass * properties.sprungArm, 0, properties.rollInertiaAboutAxis];
properties.axleCorneringStiffness = 2 * truck.model.corneringStiffness(properties.wheelLoad, ...
    properties.wheelLoad, parameters);
properties.halfLength = [truckParameters.cgToFrontAxle_m + truckParameters.frontOverhang_m, ...
    truckParameters.cgToRearAxle_m + truckParameters.rearOverhang_m];
properties.halfWidth = truckParameters.bodyWidth_m / 2;
end
