function [height_m, history] = estimateLoadHeight(sensors, p)
%ESTIMATELOADHEIGHT Height of the trailer's sprung mass from its roll while driving.
%   The roll equation of the trailer's body about its roll axis is linear in the unknown
%   m * h (mass times arm):  m*h * (sideways acceleration + g * roll) = suspension moment + hitch moment
%   + roll inertia * roll acceleration. Both sides are low-pass filtered with p.loadHeight.filterTime_s,
%   which also turns the roll acceleration into a filtered difference of the roll rate, and m*h follows
%   from recursive least squares. The load's mass is taken as known, from the pressure in the trailer's
%   air springs. sensors has one row per sample: time, both roll angles, both roll rates, and the
%   trailer body's sideways acceleration measured at its roll axis.
c = p.combination;
mass = c.sprungMass_kg(2);
step = sensors.time(2) - sensors.time(1);
keep = exp(-step / p.loadHeight.filterTime_s);
suspension = c.rollStiffness_Nmprad(3) * sensors.roll(:, 2) + c.rollDamping_Nmsprad(3) * sensors.rollRate(:, 2) ...
    + c.hitchRollStiffness_Nmprad * (sensors.roll(:, 2) - sensors.roll(:, 1)) + c.hitchRollDamping_Nmsprad * (sensors.rollRate(:, 2) - sensors.rollRate(:, 1));
q = truck.combination.vehicleProperties(p);
% The hitch carries this share of the trailer's weight and, in a steady turn, of its sideways force. Both
% act above the roll axis and hold the body up.
hitchMass = q.trailerMass * q.trailerAxleArm / c.hitchToTrailerAxle_m;
moment = suspension + hitchMass * q.hitchArm(2) * (sensors.acceleration + p.gravity_mps2 * sensors.roll(:, 2));
drive = sensors.acceleration + p.gravity_mps2 * sensors.roll(:, 2);

lowPass = @(x) filter(1 - keep, [1, -keep], x);
filteredRate = (sensors.rollRate(:, 2) - lowPass(sensors.rollRate(:, 2))) / p.loadHeight.filterTime_s;
moment = lowPass(moment);
drive = lowPass(drive);
arm = c.sprungCgHeight_m(2) - c.rollAxisHeight_m(2);
history = zeros(size(moment));
for pass = 1:4
    inertia = c.sprungRollInertia_kgm2(2) + mass * arm^2;
    top = cumsum(drive .* (moment + inertia * filteredRate));
    history = top ./ max(cumsum(drive.^2), eps) / mass + c.rollAxisHeight_m(2);
    arm = history(end) - c.rollAxisHeight_m(2);
end
height_m = history(end);
end
