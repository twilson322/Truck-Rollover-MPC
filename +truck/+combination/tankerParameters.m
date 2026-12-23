function p = tankerParameters(p, fill, isLiquid)
%TANKERPARAMETERS The combination with a round tank filled to a share fill, either free to slosh or frozen.
c = p.combination;
t = p.tank;
s = truck.combination.slosh(fill, p);
liquidHeight = t.centerHeight_m - s.length_m;
empty = t.emptySprungMass_kg;
c.yawInertia_kgm2(2) = t.emptyYawInertia_kgm2 + s.mass_kg * t.length_m^2 / 12;
if isLiquid
    c.sprungMass_kg(2) = empty;
    c.sprungCgHeight_m(2) = t.emptySprungCgHeight_m;
    c.sprungRollInertia_kgm2(2) = t.emptyRollInertia_kgm2;
    c.liquid.mass_kg = s.mass_kg;
    c.liquid.pivotHeight_m = t.centerHeight_m;
    c.liquid.length_m = s.length_m;
    c.liquid.swingInertiaRatio = s.swingInertiaRatio;
else
    total = empty + s.mass_kg;
    height = (empty * t.emptySprungCgHeight_m + s.mass_kg * liquidHeight) / total;
    c.sprungMass_kg(2) = total;
    c.sprungCgHeight_m(2) = height;
    c.sprungRollInertia_kgm2(2) = t.emptyRollInertia_kgm2 + empty * (t.emptySprungCgHeight_m - height)^2 + s.mass_kg * (liquidHeight - height)^2;
    c.liquid.mass_kg = 0;
end
p.combination = c;
end
