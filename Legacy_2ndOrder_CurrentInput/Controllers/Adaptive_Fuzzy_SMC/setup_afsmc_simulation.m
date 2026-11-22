%% setup_afsmc_simulation.m
% Load the independently validated AFSMC configuration for Simulink.

clearvars -except out;
clc;

this_file = mfilename('fullpath');
afsmc_folder = fileparts(this_file);
design_file = fullfile(afsmc_folder, 'afsmc_initial_design.mat');

if ~isfile(design_file)
    error(['afsmc_initial_design.mat was not found. Run design_afsmc.m ', ...
           'before setting up the Simulink model.']);
end

load(design_file, 'p', 'af', 'afsmc_final');

initial_state = [p.x_init; p.v_init];
theta_initial = af.theta_initial;
x_reference = p.x_ref;

current_min = p.current_min;
current_max = p.current_max;

% Fixed-layout vector supplied to the MATLAB Function block:
% [m, g, k, lambda, k_s, phi, gamma, e_scale, s_scale,
%  center_1, center_2, center_3, mf_sigma, theta_min, theta_max]
afsmc_cfg = [ ...
    p.m;
    p.g;
    p.k;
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

if numel(afsmc_cfg) ~= 15
    error('AFSMC configuration vector must contain exactly 15 values.');
end

fprintf('\n===== AFSMC SIMULINK SETUP =====\n');
fprintf('Initial position:       %.9f mm\n', 1000*initial_state(1));
fprintf('Initial velocity:       %.9f m/s\n', initial_state(2));
fprintf('Reference position:     %.9f mm\n', 1000*x_reference);
fprintf('Initial theta size:     %d\n', numel(theta_initial));
fprintf('lambda / k_s / phi:     %.6g / %.6g / %.6g\n', ...
        af.lambda, af.k_s, af.phi);
fprintf('Gamma:                  %.6g\n', af.gamma);
fprintf('Current limits:         [%.6g, %.6g] A\n', ...
        current_min, current_max);
fprintf('Configuration length:   %d\n', numel(afsmc_cfg));
