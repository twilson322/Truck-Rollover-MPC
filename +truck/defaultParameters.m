function parameters = defaultParameters()
%DEFAULTPARAMETERS Every tunable value in the project, in SI units unless the name says otherwise.
%   Part 1 is a loaded two-axle straight truck. Axle arrays are ordered [front, rear].
parameters.gravity_mps2 = 9.81;

% Mass and geometry. The sprung mass rolls about a roll axis through the two roll centers; the
% unsprung masses (axles and wheels) only translate.
parameters.truck.sprungMass_kg = 16000;
parameters.truck.unsprungMass_kg = [700, 1300];
parameters.truck.cgToFrontAxle_m = 3.3;
parameters.truck.cgToRearAxle_m = 2.7;
parameters.truck.sprungCgHeight_m = 2.0;
parameters.truck.unsprungCgHeight_m = 0.5;
parameters.truck.rollCenterHeight_m = [0.6, 0.9];
parameters.truck.trackWidth_m = 2.0;
parameters.truck.yawInertia_kgm2 = 1.0e5;
parameters.truck.sprungRollInertia_kgm2 = 1.7e4;
parameters.truck.rollStiffness_Nmprad = [4.5e5, 1.3e6];
parameters.truck.rollDamping_Nmsprad = [5.0e4, 1.0e5];
parameters.truck.bodyWidth_m = 2.55;
parameters.truck.frontOverhang_m = 1.3;
parameters.truck.rearOverhang_m = 2.7;

% Tires: Magic Formula lateral force per wheel position, with load-dependent cornering stiffness
% C_alpha = loadStiffness * Fz0 * sin(2 * atan(Fz / (loadShape * Fz0))). The rear positions are dual
% tires, treated as one stiffer tire. Front tires are less stiff per unit load, so the truck
% understeers.
parameters.tire.loadStiffness_prad = [5.0, 6.5];
parameters.tire.loadShape = 2.0;
parameters.tire.shapeFactor = 1.3;
parameters.tire.curvatureFactor = -0.2;
parameters.tire.friction = 0.8;
parameters.tire.relaxationLength_m = 0.6;

% Steering, as road-wheel angle.
parameters.steer.maxAngle_rad = 30 * pi / 180;
parameters.steer.maxRate_radps = 40 * pi / 180;
parameters.steer.lag_s = 0.05;

% Plant integration.
parameters.sim.step_s = 0.002;
parameters.sim.log_Hz = 100;

% Road and the emergency swerve at highway speed.
parameters.road.laneWidth_m = 3.7;
parameters.road.edgeMargin_m = 0.2;
parameters.scenario.speed_mps = 90 / 3.6;
parameters.scenario.obstacleDistance_m = 40;
parameters.scenario.obstacleLength_m = 4.5;
parameters.scenario.obstacleWidth_m = 1.8;
parameters.scenario.clearance_m = 0.3;
parameters.scenario.duration_s = 7;
% The study repeats the swerve with the car at each of these distances.
parameters.scenario.distanceSweep_m = 30:5:60;

% Linear time-varying MPC. Its model is relinearized at the current speed every step.
parameters.mpc.rate_Hz = 20;
parameters.mpc.horizonSteps = 60;
parameters.mpc.ltrLimit = 0.8;
% Each axle's slip angle stays where the linear tire model the MPC predicts with is within about 7%
% of the Magic Formula.
parameters.mpc.slipLimit_rad = 0.08;
parameters.mpc.lateralWeight_pm2 = 1;
parameters.mpc.headingWeight_prad2 = 200;
parameters.mpc.yawRateWeight = 5;
parameters.mpc.ltrWeight = 2;
parameters.mpc.steerWeight_prad2 = 50;
parameters.mpc.steerRateWeight = 5;
parameters.mpc.slackLinearWeight = 1e4;
parameters.mpc.slackQuadraticWeight = 1e6;
parameters.mpc.solverTolerance = 1e-8;
parameters.mpc.solverMaxIterations = 60;

% Preview driver baseline: it aims the point predictedTime ahead at the target lane center.
parameters.driver.rate_Hz = 50;
parameters.driver.previewTime_s = 1.2;
parameters.driver.reactionDelay_s = 0;
parameters.driver.previewSweep_s = 0.6:0.1:2.4;

% Static rollover threshold: a constant-speed turn whose steering tightens slowly.
parameters.threshold.speed_mps = 90 / 3.6;
parameters.threshold.steerRate_radps = 0.2 * pi / 180;

% Tractor and semitrailer. Units are ordered [tractor, trailer] and axle groups [steer, drive
% tandem, trailer tandem], each group treated as one axle. Distances along the tractor are from its
% center of mass, and along the trailer from the hitch.
combination.sprungMass_kg = [5200, 26000];
combination.unsprungMass_kg = [600, 1700, 1500];
combination.yawInertia_kgm2 = [3.0e4, 3.6e5];
combination.sprungRollInertia_kgm2 = [3.0e3, 3.2e4];
combination.steerAxle_m = 1.6;
combination.driveAxle_m = 3.6;
combination.hitch_m = 3.3;
combination.hitchToTrailerCg_m = 5.8;
combination.hitchToTrailerAxle_m = 11.8;
combination.trailerRear_m = 14.6;
combination.frontOverhang_m = 1.3;
combination.bodyWidth_m = 2.55;
combination.sprungCgHeight_m = [1.0, 2.0];
combination.unsprungCgHeight_m = 0.5;
combination.hitchHeight_m = 1.1;
combination.rollAxisHeight_m = [0.6, 0.75];
combination.trackWidth_m = [2.05, 1.95, 1.95];
combination.rollStiffness_Nmprad = [2.5e5, 1.5e6, 2.2e6];
combination.rollDamping_Nmsprad = [1.5e4, 8.0e4, 1.2e5];
% The hitch plate passes roll moment between the units through this stiffness.
combination.hitchRollStiffness_Nmprad = 2.5e6;
combination.hitchRollDamping_Nmsprad = 3.0e4;
combination.loadStiffness_prad = [5.0, 6.5, 6.5];
combination.jackknifeAngle_rad = 60 * pi / 180;

% Brakes and wheels, one value per axle group side. Air brakes build torque with a lag. Full braking
% asks for more than the tires can hold, so the wheels lock without ABS.
combination.wheelRadius_m = 0.5;
combination.wheelInertia_kgm2 = [12, 60, 60];
combination.slipStiffnessRatio = 1.5;
combination.forwardShapeFactor = 1.6;
combination.brakeLag_s = 0.15;
combination.fullBrakeTorqueShare = 1.1;
combination.abs.enabled = true;
combination.abs.rate_Hz = 100;
combination.abs.releaseSlip = 0.12;
combination.abs.applySlip = 0.10;
combination.abs.releaseTime_s = 0.05;
combination.abs.applyTime_s = 0.05;
% Braking simulations end at this speed, below which the slip model is no longer meaningful.
combination.endSpeed_mps = 3;
combination.loadTransferLag_s = 0.05;
combination.cruiseGain_Nspm = 4.0e4;

% Liquid load, modeled as a pendulum in the trailer. 0 is a solid load.
combination.liquid.mass_kg = 0;
combination.liquid.pivotHeight_m = 2.1;
combination.liquid.length_m = 0.6;
% Swing inertia over that of a point mass at length_m. It sets the sloshing frequency separately
% from how far the liquid's weight moves in a steady turn.
combination.liquid.swingInertiaRatio = 1;
combination.liquid.dampingRatio = 0.02;
% Side wind as a force on the trailer's side.
combination.wind.sideArea_m2 = 38;
combination.wind.dragCoefficient = 1.2;
combination.wind.centerHeight_m = 2.3;
combination.wind.airDensity_kgpm3 = 1.225;
parameters.combination = combination;

% SAE J2179 rearward amplification: one lane-change steering cycle at 88 km/h and 0.15 g at the
% steer axle.
parameters.amplification.speed_mps = 88 / 3.6;
parameters.amplification.lateralAcceleration_g = 0.15;
parameters.amplification.period_s = 2.5;
parameters.amplification.periodSweep_s = [1.5, 2, 2.5, 3, 4, 5];
parameters.amplification.speedSweep_mps = (60:10:110) / 3.6;

parameters.braking.speed_mps = 90 / 3.6;
% Braking in a curve: a steady turn at this lateral acceleration, on dry and on wet road.
parameters.braking.curveAcceleration_g = [0.2, 0.1];
parameters.braking.wetFriction = 0.35;

% Preview driver and MPC for the combination's swerve, at the distances in swerve.distanceSweep_m.
parameters.swerve.distanceSweep_m = 25:5:75;
parameters.swerve.duration_s = 9;
parameters.swerve.previewSweep_s = 0.8:0.2:2.6;

% Tanker: a round tank of this radius and length, filled to a share of its volume. The loads are
% compared at equal fill with the liquid free to move and frozen in place.
parameters.tank.radius_m = 1.0;
parameters.tank.length_m = 11.5;
parameters.tank.density_kgpm3 = 1000;
parameters.tank.centerHeight_m = 2.1;
parameters.tank.emptySprungMass_kg = 5500;
parameters.tank.emptySprungCgHeight_m = 1.7;
parameters.tank.emptyRollInertia_kgm2 = 7.0e3;
parameters.tank.emptyYawInertia_kgm2 = 1.0e5;
parameters.tank.fillSweep = [0.3, 0.4, 0.5, 0.6, 0.7];
parameters.tank.obstacleDistance_m = 40;
% A steering step held for stepDuration_s, sized for a steady lateral acceleration.
parameters.tank.stepDuration_s = 6;
parameters.tank.stepSweep_g = 0.16:0.02:0.5;

% Load-height estimation. The trailer's real height differs from the one the MPC was given. The
% estimator listens to noisy roll and acceleration sensors while the driver wanders gently in the
% lane.
parameters.loadHeight.believed_m = 2.0;
parameters.loadHeight.sweep_m = [1.6, 1.8, 2.0, 2.2, 2.4, 2.6, 2.8];
parameters.loadHeight.wander_rad = 0.006;
parameters.loadHeight.wanderPeriod_s = 5;
parameters.loadHeight.wanderDuration_s = 20;
parameters.loadHeight.rollNoise_rad = 0.001;
parameters.loadHeight.rollRateNoise_radps = 0.003;
parameters.loadHeight.accelerationNoise_mps2 = 0.1;
parameters.loadHeight.sampleRate_Hz = 50;
parameters.loadHeight.filterTime_s = 0.2;
parameters.loadHeight.obstacleDistance_m = 40;

parameters.crosswind.speedSweep_mps = 0:5:40;
parameters.crosswind.riseTime_s = 0.3;
parameters.crosswind.emptySprungMass_kg = 5500;
parameters.crosswind.emptySprungCgHeight_m = 1.7;
end
