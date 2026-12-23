function runStudy(studyName)
%RUNSTUDY Runs one study with the default parameters and saves it to results/. 'threshold' static
%   rollover threshold from a slowly tightening turn (about 1 min) 'swerve' emergency swerve:
%   preview driver sweep and the MPC, at several distances (about 12 min) 'model' the MPC's linear
%   model against the plant in a small steering pulse (under a minute) 'amplification' how much
%   harder the trailer is thrown than the tractor (about 5 min) 'braking' full braking with and
%   without ABS, straight and in a curve (about 5 min) 'combinationSwerve' the tractor and
%   semitrailer's swerve (about 20 min) 'tanker' a sloshing load at several fill levels (about 15
%   min) 'loadHeight' estimating the load's height and using it in the MPC (about 10 min)
%   'crosswind' the swerve in a sudden side wind (about 8 min)
repositoryRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(repositoryRoot);
parameters = truck.defaultParameters();
truck.validateParameters(parameters);
switch studyName
    case 'threshold'
        study = truck.analysis.thresholdStudy(parameters);
    case 'swerve'
        study = truck.analysis.swerveStudy(parameters);
    case 'model'
        study = truck.analysis.modelStudy(parameters);
    case 'amplification'
        study = truck.analysis.amplificationStudy(parameters);
    case 'braking'
        study = truck.analysis.brakingStudy(parameters);
    case 'combinationSwerve'
        study = truck.analysis.combinationSwerveStudy(parameters);
    case 'tanker'
        study = truck.analysis.tankerStudy(parameters);
    case 'loadHeight'
        study = truck.analysis.loadHeightStudy(parameters);
    case 'crosswind'
        study = truck.analysis.crosswindStudy(parameters);
    otherwise
        error('truck:unknownStudy', ...
            ['Unknown study ''%s''. Use ''threshold'', ''swerve'', ''model'', ' ...
            ['''amplification'', ''braking'', ''combinationSwerve'', ''tanker'', ' ...
            '''loadHeight'' or ''crosswind''.']], studyName);
end
save(fullfile(repositoryRoot, 'results', ['study_', studyName, '.mat']), 'study', '-v7');
end
