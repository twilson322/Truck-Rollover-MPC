function testSloshFrequency()
%TESTSLOSHFREQUENCY The first sloshing frequency of a half-full round tank matches the published
%   value of frequency^2 * radius / g = 1.3557 (McIver, 1989), a nearly empty one swings like a
%   pendulum as long as the radius, and the liquid's center of mass is where the area's centroid is.
parameters = truck.defaultParameters();
half = truck.combination.slosh(0.5, parameters);
assert(abs(half.frequencyNumber - 1.3557) < 5e-4, 'found %.4f', half.frequencyNumber);
assert(abs(half.length_m - 4 / (3 * pi) * parameters.tank.radius_m) < 1e-9, ...
    'the centroid is %.4f m down', half.length_m);
shallow = truck.combination.slosh(0.001, parameters);
assert(abs(shallow.frequencyNumber - 1) < 0.01, 'a shallow tank gives %.4f', ...
    shallow.frequencyNumber);
end
