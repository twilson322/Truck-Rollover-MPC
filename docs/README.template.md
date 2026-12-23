# Truck Emergency Maneuvers at the Rollover Limit

A loaded truck at {speedKmh} km/h finds a car stopped in its lane and has to swerve into the next lane without lifting its wheels, hitting the car or leaving the road. A model predictive controller (MPC) keeps the predicted load transfer ratio (LTR) under a limit and is compared with a preview driver model.

The project is built in three parts, each checked before the next is built on it:

1. **Rigid truck and LTR-limited MPC** (done): a two-axle box truck, the swerve, and the preview-driver baseline.
2. **Tractor and semitrailer** (done): hitch roll coupling, braked wheels with ABS, the swerve with the MPC, and the SAE J2179 lane change.
3. **Uncertain loads** (done): a sloshing tanker, side wind, and online estimation of the load's height.

Project page: {siteUrl}

## Parts 2 and 3 Results

- With a {comboLength} m, {comboTonnes} t semitrailer the MPC clears a car {comboMpc} m ahead. The best of {comboPreviews} preview drivers needs {comboDriver} m.
- Full braking in a {curveG} g dry curve: the truck jackknifes in {foldTime} s with locked wheels and folds by at most {absFold}° with ABS.
- The load's height is estimated within {heightError} cm. For a load at {heightTallest} m, that lowers the swerve's peak LTR from {heightNominalLtr} to {heightEstimateLtr} (limit {ltrLimitShown}).
- A half-full tanker lifts its wheels in steering steps above {stepSloshHalf} g. With the liquid frozen, none up to {stepCap} g did.
- Side wind the MPC does not know about: it copes up to {windLoaded} m/s loaded and {windEmpty} m/s empty.
- Rearward amplification {amplification} (SAE J2179).

## Part 1 Results

- The MPC clears a car {mpcClosest} m ahead with every wheel down and the truck on the road. The preview driver first succeeds at {driverClosest} m, with a {driverBestPreview} s preview, out of {previewCount} preview times from {previewMin} s to {previewMax} s.
- In the {studyDistance} m swerve, the MPC's peak LTR is {mpcPeakLtr} (limit {ltrLimit}), it clears the car by {mpcClearance} m and stays at least {mpcInside} m inside both edges of the road.
- Static rollover threshold: {threshold} g, against {rigidEstimate} g for a rigid truck and {compliantEstimate} g with the body's roll ({rollGradientDeg}°/g) included. The rear axle lifts first, at {firstLiftG} g.
- The MPC's predicted LTR differs from the truck's by {ltrRms} RMS and at most {ltrMax} through the swerve. Every QP solve converged, in at most {maxIterations} iterations.

## The Model

The plant has ten states: position, heading, lateral velocity, yaw rate, body roll and roll rate, road-wheel angle, and one lagged slip angle per axle. The {sprungMassT} t body rolls about the axis through the roll centers ({rollCenterFront} m front, {rollCenterRear} m rear). Tire forces come from the Magic Formula with load-dependent cornering stiffness and a {relaxation} m relaxation length. Load transfer comes from an iterated moment balance on each axle. The steering actuator has a {steerLag} s lag and a {steerRateDeg}°/s rate limit. Runs stop when every inner wheel has lifted.

The MPC runs every {mpcPeriodMs} ms over {horizonS} s, with a linear yaw-roll model that includes the actuator lag, and solves its QP ({qpVariables} variables, at least {qpRows} inequalities) with a Mehrotra interior-point method written for this project. LTR, road, obstacle and slip-angle limits are soft, and the steering limits are hard.

## Running It

```matlab
cd tests
runAllTests              % {testCount} tests, about {testSeconds} s
cd ..
addpath scripts
runStudy('threshold')    % about 1 minute
runStudy('model')        % under a minute
runStudy('swerve')       % about 12 minutes
runStudy('braking')
runStudy('combinationSwerve')   % about 30 minutes
runStudy('loadHeight')
runStudy('tanker')
runStudy('crosswind')
runStudy('amplification')
```

Then `python3 tools/export_web_data.py <site page folder> <site projects.json>` writes the page's data and this README from `results/`.

## Layout

- `+truck/defaultParameters.m`: every tunable value
- `+truck/+model`: tires, loads, the plant and the MPC's linear model
- `+truck/+combination`: the tractor and semitrailer, its MPC, the sloshing load and the height estimator
- `+truck/+control`: the MPC, the QP solver and the preview driver
- `+truck/+sim`: simulation, scene geometry and scoring
- `+truck/+analysis`: the studies
- `tests`: the automated tests
