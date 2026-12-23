function testTireForceShape()
%The Magic Formula tire pushes against its slip with an initial slope equal to the cornering stiffness, is
%odd in slip, never exceeds friction times load, gives nothing when the wheel is lifted, and gains cornering
%stiffness with load less than in proportion.
p = truck.defaultParameters();
q = truck.model.vehicleProperties(p);
nominal = q.wheelLoad;
slip = 1e-5;
slope = -truck.model.tireForce([slip, slip], nominal, nominal, p) / slip;
expected = truck.model.corneringStiffness(nominal, nominal, p);
assert(all(abs(slope ./ expected - 1) < 1e-3), 'initial slope differs from the cornering stiffness');
slips = linspace(-0.6, 0.6, 121)';
forces = truck.model.tireForce(slips, repmat(nominal, numel(slips), 1), repmat(nominal, numel(slips), 1), p);
oddness = forces + flipud(forces);
assert(max(abs(oddness(:))) < 1e-6 * max(nominal), 'force is not odd in slip');
assert(all(all(abs(forces) <= p.tire.friction * nominal + 1e-6)), 'force exceeds friction times load');
assert(all(truck.model.tireForce([0.1, 0.1], [0, 0], nominal, p) == 0), 'a lifted wheel produced force');
doubled = truck.model.corneringStiffness(2 * nominal, nominal, p);
assert(all(doubled > expected & doubled < 2 * expected), 'cornering stiffness should grow less than in proportion to load');
end
