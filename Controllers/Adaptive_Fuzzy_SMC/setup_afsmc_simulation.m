%% setup_afsmc_simulation.m
% Load frozen cascaded AFSMC+PI and nominal 3rd-order Quanser Maglev plant.
afsmc_folder = fileparts(mfilename('fullpath'));
project_root = fileparts(fileparts(afsmc_folder));
run(fullfile(project_root, 'Model', 'init_params.m'));
load(fullfile(afsmc_folder, 'afsmc_final.mat'));

theta_initial = af.theta_initial;
x_reference   = params.x0;

% Fixed-layout 15x1 vector for afsmc_controller_simulink.m
afsmc_cfg = [ ...
    params.m;
    params.g;
    params.k;
    af.lambda;
    af.k_s;
    af.phi;
    af.gamma;
    af.e_scale;
    af.s_scale;
    af.centers(:);
    af.mf_sigma;
    af.theta_min;
    af.theta_max];

assert(numel(afsmc_cfg) == 15 && all(isfinite([afsmc_cfg; kpe; kie; Kbi])), ...
    'Invalid cascaded AFSMC+PI parameters.');
fprintf('Frozen cascaded AFSMC+PI loaded; ready for Simulink or nonlinear validation.\n');