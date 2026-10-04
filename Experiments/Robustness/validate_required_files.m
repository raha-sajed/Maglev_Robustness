function validate_required_files( ...
    project_root, robustness_folder, controllers)
%VALIDATE_REQUIRED_FILES Stop early with a complete missing-file list.

model_names = [ ...
    "pid_robustness.slx";
    "lqi_robustness.slx";
    "smc_robustness.slx";
    "afsmc_robustness.slx"];

parameter_files = [ ...
    string(fullfile(project_root, ...
        'Controllers', 'PID', 'pid_final.mat'));
    string(fullfile(project_root, ...
        'Controllers', 'LQR', 'lqi_final.mat'));
    string(fullfile(project_root, ...
        'Controllers', 'SMC', 'smc_final.mat'));
    string(fullfile(project_root, ...
        'Controllers', 'Adaptive_Fuzzy_SMC', ...
        'afsmc_final.mat'))];

missing = strings(0,1);

for index = 1:numel(model_names)
    model_file = fullfile(robustness_folder, model_names(index));
    if ~isfile(model_file)
        missing(end+1,1) = model_file; %#ok<AGROW>
    end
end

for index = 1:numel(parameter_files)
    if ~isfile(parameter_files(index))
        missing(end+1,1) = parameter_files(index); %#ok<AGROW>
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
