function testParameterValidation()
%Out-of-range parameters are rejected with an error that names them, and the defaults pass.
parameters = truck.defaultParameters();
truck.validateParameters(parameters);
cases = {
    @(parameters) setfield(parameters, 'gravity_mps2', -1), 'gravity_mps2'
    @(parameters) setfield(parameters, 'truck', ...
        setfield(parameters.truck, 'sprungCgHeight_m', 0.5)), 'truck.sprungCgHeight_m'
    @(parameters) setfield(parameters, 'truck', ...
        setfield(parameters.truck, 'rollStiffness_Nmprad', [1e4, 1e4])), ...
        'truck.rollStiffness_Nmprad'
    @(parameters) setfield(parameters, 'tire', setfield(parameters.tire, 'shapeFactor', 2.5)), ...
        'tire.shapeFactor'
    @(parameters) setfield(parameters, 'mpc', setfield(parameters.mpc, 'ltrLimit', 1.2)), ...
        'mpc.ltrLimit'
    @(parameters) setfield(parameters, 'mpc', setfield(parameters.mpc, 'horizonSteps', 10)), ...
        'mpc.horizonSteps'
    @(parameters) setfield(parameters, 'mpc', setfield(parameters.mpc, 'rate_Hz', 33)), ...
        'mpc.rate_Hz'
    };
for caseIndex = 1:size(cases, 1)
    try
        truck.validateParameters(cases{caseIndex, 1}(parameters));
        error('truck:test', 'an invalid %s was accepted', cases{caseIndex, 2});
    catch caught
        assert(strcmp(caught.identifier, 'truck:invalidParameter'), 'wrong error for %s: %s', ...
            cases{caseIndex, 2}, caught.message);
        assert(~isempty(strfind(caught.message, cases{caseIndex, 2})), ...
            'message does not name %s', cases{caseIndex, 2});
    end
end
end
