function study = crosswindStudy(p)
%CROSSWINDSTUDY The MPC's swerve with a sudden side wind on the trailer that the MPC does not know about,
%   blowing toward the outside of the first turn, for a loaded and an empty trailer.
w = p.crosswind;
speed = p.scenario.speed_mps;
empty = p;
empty.combination.sprungMass_kg(2) = w.emptySprungMass_kg;
empty.combination.sprungCgHeight_m(2) = w.emptySprungCgHeight_m;
empty.combination.sprungRollInertia_kgm2(2) = p.tank.emptyRollInertia_kgm2;
empty.combination.yawInertia_kgm2(2) = p.tank.emptyYawInertia_kgm2;
trailers = {p, empty};
study.parameters = p;
study.trailers = {'loaded', 'empty'};
study.windSpeed_mps = w.speedSweep_mps;
for t = 1:2
    q = trailers{t};
    c = q.combination.wind;
    controller = truck.combination.mpcController(q);
    for k = 1:numel(w.speedSweep_mps)
        force = 0.5 * c.airDensity_kgpm3 * c.dragCoefficient * c.sideArea_m2 * w.speedSweep_mps(k)^2;
        gust = @(time) -force * min(1, time / w.riseTime_s);
        run = truck.combination.simulate(q, controller, q.swerve.duration_s, speed, gust);
        result = truck.combination.evaluate(run, q);
        study.peakLtr(k, t) = result.peakLtr;
        study.succeeded(k, t) = result.succeeded;
        study.lifted(k, t) = result.lifted;
        fprintf('%s trailer, wind %d m/s: peak LTR %.2f, ok %d\n', study.trailers{t}, w.speedSweep_mps(k), result.peakLtr, result.succeeded);
    end
end
end
