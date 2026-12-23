function p = defaultParameters()
%DEFAULTPARAMETERS Every tunable value in the project, in SI units unless the name says otherwise.
%   Part 1 is a loaded two-axle straight truck. Axle arrays are ordered [front, rear].
p.gravity_mps2 = 9.81;

% Mass and geometry. The sprung mass rolls about a roll axis through the two roll centers; the
% unsprung masses (axles and wheels) only translate.
p.truck.sprungMass_kg = 16000;
p.truck.unsprungMass_kg = [700, 1300];
p.truck.cgToFrontAxle_m = 3.3;
p.truck.cgToRearAxle_m = 2.7;
p.truck.sprungCgHeight_m = 2.0;
p.truck.unsprungCgHeight_m = 0.5;
p.truck.rollCenterHeight_m = [0.6, 0.9];
p.truck.trackWidth_m = 2.0;
p.truck.yawInertia_kgm2 = 1.0e5;
p.truck.sprungRollInertia_kgm2 = 1.7e4;
p.truck.rollStiffness_Nmprad = [4.5e5, 1.3e6];
p.truck.rollDamping_Nmsprad = [5.0e4, 1.0e5];
p.truck.bodyWidth_m = 2.55;
p.truck.frontOverhang_m = 1.3;
p.truck.rearOverhang_m = 2.7;

% Tires: Magic Formula lateral force per wheel position, with load-dependent cornering stiffness
% C_alpha = loadStiffness * Fz0 * sin(2 * atan(Fz / (loadShape * Fz0))). The rear positions are dual
% tires, treated as one stiffer tire. Front tires are less stiff per unit load, so the truck understeers.
p.tire.loadStiffness_prad = [5.0, 6.5];
p.tire.loadShape = 2.0;
p.tire.shapeFactor = 1.3;
p.tire.curvatureFactor = -0.2;
p.tire.friction = 0.8;
p.tire.relaxationLength_m = 0.6;

% Steering, as road-wheel angle.
p.steer.maxAngle_rad = 30 * pi / 180;
p.steer.maxRate_radps = 40 * pi / 180;
p.steer.lag_s = 0.05;

% Plant integration.
p.sim.step_s = 0.002;
p.sim.log_Hz = 100;

% Road and the emergency swerve at highway speed.
p.road.laneWidth_m = 3.7;
p.road.edgeMargin_m = 0.2;
p.scenario.speed_mps = 90 / 3.6;
p.scenario.obstacleDistance_m = 40;
p.scenario.obstacleLength_m = 4.5;
p.scenario.obstacleWidth_m = 1.8;
p.scenario.clearance_m = 0.3;
p.scenario.duration_s = 7;
% The study repeats the swerve with the car at each of these distances.
p.scenario.distanceSweep_m = 30:5:60;

% Linear time-varying MPC. Its model is relinearized at the current speed every step.
p.mpc.rate_Hz = 20;
p.mpc.horizonSteps = 60;
p.mpc.ltrLimit = 0.8;
% Each axle's slip angle stays where the linear tire model the MPC predicts with is within about 7% of the
% Magic Formula.
p.mpc.slipLimit_rad = 0.08;
p.mpc.lateralWeight_pm2 = 1;
p.mpc.headingWeight_prad2 = 200;
p.mpc.yawRateWeight = 5;
p.mpc.ltrWeight = 2;
p.mpc.steerWeight_prad2 = 50;
p.mpc.steerRateWeight = 5;
p.mpc.slackLinearWeight = 1e4;
p.mpc.slackQuadraticWeight = 1e6;
p.mpc.solverTolerance = 1e-8;
p.mpc.solverMaxIterations = 60;

% Preview driver baseline: it aims the point predictedTime ahead at the target lane center.
p.driver.rate_Hz = 50;
p.driver.previewTime_s = 1.2;
p.driver.reactionDelay_s = 0;
p.driver.previewSweep_s = 0.6:0.1:2.4;

% Static rollover threshold: a constant-speed turn whose steering tightens slowly.
p.threshold.speed_mps = 90 / 3.6;
p.threshold.steerRate_radps = 0.2 * pi / 180;

% Tractor and semitrailer. Units are ordered [tractor, trailer] and axle groups [steer, drive tandem,
% trailer tandem], each group treated as one axle. Distances along the tractor are from its center of
% mass, and along the trailer from the hitch.
c.sprungMass_kg = [5200, 26000];
c.unsprungMass_kg = [600, 1700, 1500];
c.yawInertia_kgm2 = [3.0e4, 3.6e5];
c.sprungRollInertia_kgm2 = [3.0e3, 3.2e4];
c.steerAxle_m = 1.6;
c.driveAxle_m = 3.6;
c.hitch_m = 3.3;
c.hitchToTrailerCg_m = 5.8;
c.hitchToTrailerAxle_m = 11.8;
c.trailerRear_m = 14.6;
c.frontOverhang_m = 1.3;
c.bodyWidth_m = 2.55;
c.sprungCgHeight_m = [1.0, 2.0];
c.unsprungCgHeight_m = 0.5;
c.hitchHeight_m = 1.1;
c.rollAxisHeight_m = [0.6, 0.75];
c.trackWidth_m = [2.05, 1.95, 1.95];
c.rollStiffness_Nmprad = [2.5e5, 1.5e6, 2.2e6];
c.rollDamping_Nmsprad = [1.5e4, 8.0e4, 1.2e5];
% The hitch plate passes roll moment between the units through this stiffness.
c.hitchRollStiffness_Nmprad = 2.5e6;
c.hitchRollDamping_Nmsprad = 3.0e4;
c.loadStiffness_prad = [5.0, 6.5, 6.5];
c.jackknifeAngle_rad = 60 * pi / 180;

% Brakes and wheels, one value per axle group side. Air brakes build torque with a lag. Full braking
% asks for more than the tires can hold, so the wheels lock without ABS.
c.wheelRadius_m = 0.5;
c.wheelInertia_kgm2 = [12, 60, 60];
c.slipStiffnessRatio = 1.5;
c.forwardShapeFactor = 1.6;
c.brakeLag_s = 0.15;
c.fullBrakeTorqueShare = 1.1;
c.abs.enabled = true;
c.abs.rate_Hz = 100;
c.abs.releaseSlip = 0.12;
c.abs.applySlip = 0.10;
c.abs.releaseTime_s = 0.05;
c.abs.applyTime_s = 0.05;
% Braking simulations end at this speed, below which the slip model is no longer meaningful.
c.endSpeed_mps = 3;
c.loadTransferLag_s = 0.05;
c.cruiseGain_Nspm = 4.0e4;

% Liquid load, modeled as a pendulum in the trailer. 0 is a solid load.
c.liquid.mass_kg = 0;
c.liquid.pivotHeight_m = 2.1;
c.liquid.length_m = 0.6;
% Swing inertia over that of a point mass at length_m. It sets the sloshing frequency separately from
% how far the liquid's weight moves in a steady turn.
c.liquid.swingInertiaRatio = 1;
c.liquid.dampingRatio = 0.02;
% Side wind as a force on the trailer's side.
c.wind.sideArea_m2 = 38;
c.wind.dragCoefficient = 1.2;
c.wind.centerHeight_m = 2.3;
c.wind.airDensity_kgpm3 = 1.225;
p.combination = c;

% SAE J2179 rearward amplification: one lane-change steering cycle at 88 km/h and 0.15 g at the steer axle.
p.amplification.speed_mps = 88 / 3.6;
p.amplification.lateralAcceleration_g = 0.15;
p.amplification.period_s = 2.5;
p.amplification.periodSweep_s = [1.5, 2, 2.5, 3, 4, 5];
p.amplification.speedSweep_mps = (60:10:110) / 3.6;

p.braking.speed_mps = 90 / 3.6;
% Braking in a curve: a steady turn at this lateral acceleration, on dry and on wet road.
p.braking.curveAcceleration_g = [0.2, 0.1];
p.braking.wetFriction = 0.35;

% Preview driver and MPC for the combination's swerve, at the distances in swerve.distanceSweep_m.
p.swerve.distanceSweep_m = 25:5:75;
p.swerve.duration_s = 9;
p.swerve.previewSweep_s = 0.8:0.2:2.6;

% Tanker: a round tank of this radius and length, filled to a share of its volume. The loads are compared
% at equal fill with the liquid free to move and frozen in place.
p.tank.radius_m = 1.0;
p.tank.length_m = 11.5;
p.tank.density_kgpm3 = 1000;
p.tank.centerHeight_m = 2.1;
p.tank.emptySprungMass_kg = 5500;
p.tank.emptySprungCgHeight_m = 1.7;
p.tank.emptyRollInertia_kgm2 = 7.0e3;
p.tank.emptyYawInertia_kgm2 = 1.0e5;
p.tank.fillSweep = [0.3, 0.4, 0.5, 0.6, 0.7];
p.tank.obstacleDistance_m = 40;
% A steering step held for stepDuration_s, sized for a steady lateral acceleration.
p.tank.stepDuration_s = 6;
p.tank.stepSweep_g = 0.16:0.02:0.5;

% Load-height estimation. The trailer's real height differs from the one the MPC was given. The estimator
% listens to noisy roll and acceleration sensors while the driver wanders gently in the lane.
p.loadHeight.believed_m = 2.0;
p.loadHeight.sweep_m = [1.6, 1.8, 2.0, 2.2, 2.4, 2.6, 2.8];
p.loadHeight.wander_rad = 0.006;
p.loadHeight.wanderPeriod_s = 5;
p.loadHeight.wanderDuration_s = 20;
p.loadHeight.rollNoise_rad = 0.001;
p.loadHeight.rollRateNoise_radps = 0.003;
p.loadHeight.accelerationNoise_mps2 = 0.1;
p.loadHeight.sampleRate_Hz = 50;
p.loadHeight.filterTime_s = 0.2;
p.loadHeight.obstacleDistance_m = 40;

p.crosswind.speedSweep_mps = 0:5:40;
p.crosswind.riseTime_s = 0.3;
p.crosswind.emptySprungMass_kg = 5500;
p.crosswind.emptySprungCgHeight_m = 1.7;
end
