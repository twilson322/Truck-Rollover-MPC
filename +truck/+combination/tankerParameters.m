function parameters = tankerParameters(parameters, fill, isLiquid)
%TANKERPARAMETERS The combination with a round tank filled to a share fill, either free to slosh or
%frozen.
combination = parameters.combination;
tank = parameters.tank;
tanker = truck.combination.slosh(fill, parameters);
liquidHeight = tank.centerHeight_m - tanker.length_m;
empty = tank.emptySprungMass_kg;
combination.yawInertia_kgm2(2) = tank.emptyYawInertia_kgm2 + tanker.mass_kg * tank.length_m^2 / 12;
if isLiquid
    combination.sprungMass_kg(2) = empty;
    combination.sprungCgHeight_m(2) = tank.emptySprungCgHeight_m;
    combination.sprungRollInertia_kgm2(2) = tank.emptyRollInertia_kgm2;
    combination.liquid.mass_kg = tanker.mass_kg;
    combination.liquid.pivotHeight_m = tank.centerHeight_m;
    combination.liquid.length_m = tanker.length_m;
    combination.liquid.swingInertiaRatio = tanker.swingInertiaRatio;
else
    total = empty + tanker.mass_kg;
    height = (empty * tank.emptySprungCgHeight_m + tanker.mass_kg * liquidHeight) / total;
    combination.sprungMass_kg(2) = total;
    combination.sprungCgHeight_m(2) = height;
    combination.sprungRollInertia_kgm2(2) = tank.emptyRollInertia_kgm2 + ...
        empty * (tank.emptySprungCgHeight_m - height)^2 + ...
        tanker.mass_kg * (liquidHeight - height)^2;
    combination.liquid.mass_kg = 0;
end
parameters.combination = combination;
end
