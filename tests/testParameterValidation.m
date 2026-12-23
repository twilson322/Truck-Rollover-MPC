function testParameterValidation()
%Out-of-range parameters are rejected with an error that names them, and the defaults pass.
p = truck.defaultParameters();
truck.validateParameters(p);
cases = {
    @(p) setfield(p, 'gravity_mps2', -1), 'gravity_mps2'
    @(p) setfield(p, 'truck', setfield(p.truck, 'sprungCgHeight_m', 0.5)), 'truck.sprungCgHeight_m'
    @(p) setfield(p, 'truck', setfield(p.truck, 'rollStiffness_Nmprad', [1e4, 1e4])), 'truck.rollStiffness_Nmprad'
    @(p) setfield(p, 'tire', setfield(p.tire, 'shapeFactor', 2.5)), 'tire.shapeFactor'
    @(p) setfield(p, 'mpc', setfield(p.mpc, 'ltrLimit', 1.2)), 'mpc.ltrLimit'
    @(p) setfield(p, 'mpc', setfield(p.mpc, 'horizonSteps', 10)), 'mpc.horizonSteps'
    @(p) setfield(p, 'mpc', setfield(p.mpc, 'rate_Hz', 33)), 'mpc.rate_Hz'
    };
for k = 1:size(cases, 1)
    try
        truck.validateParameters(cases{k, 1}(p));
        error('truck:test', 'an invalid %s was accepted', cases{k, 2});
    catch caught
        assert(strcmp(caught.identifier, 'truck:invalidParameter'), 'wrong error for %s: %s', cases{k, 2}, caught.message);
        assert(~isempty(strfind(caught.message, cases{k, 2})), 'message does not name %s', cases{k, 2});
    end
end
end
