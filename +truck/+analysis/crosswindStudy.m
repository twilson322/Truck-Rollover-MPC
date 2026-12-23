function study = crosswindStudy(parameters)
%CROSSWINDSTUDY The MPC's swerve with a sudden side wind on the trailer that the MPC does not know
%   about, blowing toward the outside of the first turn, for a loaded and an empty trailer.
crosswind = parameters.crosswind;
speed = parameters.scenario.speed_mps;
empty = parameters;
empty.combination.sprungMass_kg(2) = crosswind.emptySprungMass_kg;
empty.combination.sprungCgHeight_m(2) = crosswind.emptySprungCgHeight_m;
empty.combination.sprungRollInertia_kgm2(2) = parameters.tank.emptyRollInertia_kgm2;
empty.combination.yawInertia_kgm2(2) = parameters.tank.emptyYawInertia_kgm2;
trailers = {parameters, empty};
study.parameters = parameters;
study.trailers = {'loaded', 'empty'};
study.windSpeed_mps = crosswind.speedSweep_mps;
for caseIndex = 1:2
    properties = trailers{caseIndex};
    wind = properties.combination.wind;
    controller = truck.combination.mpcController(properties);
    for speedIndex = 1:numel(crosswind.speedSweep_mps)
        force = 0.5 * wind.airDensity_kgpm3 * wind.dragCoefficient * wind.sideArea_m2 * ...
            crosswind.speedSweep_mps(speedIndex)^2;
        gust = @(time) -force * min(1, time / crosswind.riseTime_s);
        run = truck.combination.simulate(properties, controller, properties.swerve.duration_s, ...
            speed, gust);
        result = truck.combination.evaluate(run, properties);
        study.peakLtr(speedIndex, caseIndex) = result.peakLtr;
        study.succeeded(speedIndex, caseIndex) = result.succeeded;
        study.lifted(speedIndex, caseIndex) = result.lifted;
        fprintf('%s trailer, wind %d m/s: peak LTR %.2f, ok %d\n', study.trailers{caseIndex}, ...
            crosswind.speedSweep_mps(speedIndex), result.peakLtr, result.succeeded);
    end
end
end
