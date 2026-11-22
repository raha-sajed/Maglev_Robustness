function output = create_disturbance_run_folder(project_root)
%CREATE_DISTURBANCE_RUN_FOLDER Allocate a readable run without overwriting data.
parent = fullfile(project_root,'Results','Disturbance','nominal_force_v1');
if ~isfolder(parent), mkdir(parent); end
index = 1;
while isfolder(fullfile(parent,sprintf('run_%03d',index)))
    index = index+1;
end
output = fullfile(parent,sprintf('run_%03d',index));
mkdir(output);
mkdir(fullfile(output,'diagnostics'));
mkdir(fullfile(output,'traces'));
end
