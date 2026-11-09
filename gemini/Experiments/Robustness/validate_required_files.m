function validate_required_files( ...
    project_root, robustness_folder, controllers)
%VALIDATE_REQUIRED_FILES Stop early with a complete missing-file list.

model_names = [ ...
    "pid_robustness.slx";
    "lqi_robustness.slx";
    "smc_robustness.slx";
    "afsmc_robustness.slx"];

parameter_names = [ ...
    "pid_final.mat";
    "lqi_final.mat";
    "smc_final.mat";
    "afsmc_final.mat"];

missing = strings(0,1);

for index = 1:numel(model_names)
    model_file = fullfile(robustness_folder, model_names(index));
    if ~isfile(model_file)
        missing(end+1,1) = model_file; %#ok<AGROW>
    end
end

for index = 1:numel(parameter_names)
    try
        resolve_controller_file( ...
            project_root, parameter_names(index));
    catch ME
        missing(end+1,1) = string(ME.message); %#ok<AGROW>
    end
end

if ~isempty(missing)
    fprintf('\nRequired files missing:\n');
    fprintf('  %s\n', missing);
    error(['Preflight failed. Create/copy all four robustness ', ...
        'models and verify frozen parameter files first.']);
end

assert(numel(controllers) == 4, ...
    'Exactly four frozen controllers are required.');

end
