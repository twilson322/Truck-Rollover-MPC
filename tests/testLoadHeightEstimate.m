function testLoadHeightEstimate()
%TESTLOADHEIGHTESTIMATE From gentle steering with noisy sensors, the estimator finds a load 0.6 m higher
%   than believed within 5 cm.
p = truck.defaultParameters();
p.loadHeight.sweep_m = 2.6;
p.swerve.duration_s = 0.1;
study = truck.analysis.loadHeightStudy(p);
assert(abs(study.estimate_m - 2.6) < 0.05, 'estimated %.2f m', study.estimate_m);
end
