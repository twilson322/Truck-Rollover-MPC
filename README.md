# Truck Emergency Maneuvers at the Rollover Limit

A loaded truck at 90 km/h finds a car stopped in its lane and has to swerve into the next lane without lifting its wheels, hitting the car or leaving the road. A model predictive controller (MPC) keeps the predicted load transfer ratio (LTR) under a limit and is compared with a preview driver model.

The project is built in three parts, each checked before the next is built on it:

1. **Rigid truck and LTR-limited MPC** (done): a two-axle box truck, the swerve, and the preview-driver baseline.
2. **Tractor and semitrailer** (done): hitch roll coupling, braked wheels with ABS, the swerve with the MPC, and the SAE J2179 lane change.
3. **Uncertain loads** (done): a sloshing tanker, side wind, and online estimation of the load's height.

Project page: https://whoistristanwilson.com/truck-rollover-limit/

## Parts 2 and 3 Results

- With a 21 m, 35 t semitrailer the MPC clears a car 40 m ahead. The best of 10 preview drivers needs 65 m.
- Full braking in a 0.2 g dry curve: the truck jackknifes in 2.0 s with locked wheels and folds by at most 2.9° with ABS.
- The load's height is estimated within 3 cm. For a load at 2.8 m, that lowers the swerve's peak LTR from 0.89 to 0.68 (limit 0.8).
- A half-full tanker lifts its wheels in steering steps above 0.44 g. With the liquid frozen, none up to 0.5 g did.
- Side wind the MPC does not know about: it copes up to 25 m/s loaded and 10 m/s empty.
- Rearward amplification 0.86 (SAE J2179).

## Part 1 Results

- The MPC clears a car 40 m ahead with every wheel down and the truck on the road. The preview driver first succeeds at 50 m, with a 1.8 s preview, out of 19 preview times from 0.6 s to 2.4 s.
- In the 40 m swerve, the MPC's peak LTR is 0.52 (limit 0.8), it clears the car by 0.32 m and stays at least 0.39 m inside both edges of the road.
- Static rollover threshold: 0.509 g, against 0.545 g for a rigid truck and 0.508 g with the body's roll (7.1°/g) included. The rear axle lifts first, at 0.411 g.
- The MPC's predicted LTR differs from the truck's by 0.015 RMS and at most 0.051 through the swerve. Every QP solve converged, in at most 16 iterations.

## The Model

The plant has ten states: position, heading, lateral velocity, yaw rate, body roll and roll rate, road-wheel angle, and one lagged slip angle per axle. The 16 t body rolls about the axis through the roll centers (0.6 m front, 0.9 m rear). Tire forces come from the Magic Formula with load-dependent cornering stiffness and a 0.6 m relaxation length. Load transfer comes from an iterated moment balance on each axle. The steering actuator has a 0.05 s lag and a 40°/s rate limit. Runs stop when every inner wheel has lifted.

The MPC runs every 50 ms over 3.0 s, with a linear yaw-roll model that includes the actuator lag, and solves its QP (64 variables, at least 964 inequalities) with a Mehrotra interior-point method written for this project. LTR, road, obstacle and slip-angle limits are soft, and the steering limits are hard.

## Running It

```matlab
cd tests
runAllTests              % 14 tests, about 170 s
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
