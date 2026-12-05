function [i_cmd, s_out, e_out, delta_hat_out, theta_dot, ...
          radicand_out, accel_command_out, projection_out] = ...
          afsmc_controller_simulink( ...
          x, v, x_ref, theta_hat, cfg)
%#codegen
% Adaptive Fuzzy-SMC controller for a Simulink MATLAB Function block.
%
% Inputs
%   x          scalar position, m
%   v          scalar velocity, m/s
%   x_ref      scalar reference position, m
%   theta_hat  9x1 adaptive consequent vector
%   cfg        15x1 configuration vector from setup_afsmc_simulation.m
%
% Outputs
%   i_cmd              raw current command, A
%   s_out              sliding variable, m/s
%   e_out              position error, m
%   delta_hat_out      fuzzy uncertainty estimate, m/s^2
%   theta_dot          9x1 adaptive-parameter derivative
%   radicand_out       raw current radicand, A^2
%   accel_command_out  nominal magnetic-acceleration command, m/s^2
%   projection_out     1 when any projection boundary blocks adaptation
%
% The physical current Saturation block remains external.

%% Explicit output sizes for Simulink code generation
i_cmd = 0.0;
s_out = 0.0;
e_out = 0.0;
delta_hat_out = 0.0;
theta_dot = zeros(9,1);
radicand_out = 0.0;
accel_command_out = 0.0;
projection_out = 0.0;

%% Scalar states and fixed-size adaptive vector
x_scalar = x(1);
v_scalar = v(1);
x_ref_scalar = x_ref(1);

theta = zeros(9,1);
for j = 1:9
    theta(j) = theta_hat(j);
end

%% Unpack fixed-layout configuration vector
m = cfg(1);
g = cfg(2);
k = cfg(3);
lambda = cfg(4);
k_s = cfg(5);
phi = cfg(6);
gamma = cfg(7);
e_scale = cfg(8);
s_scale = cfg(9);

centers = zeros(3,1);
centers(1) = cfg(10);
centers(2) = cfg(11);
centers(3) = cfg(12);

mf_sigma = cfg(13);
theta_min = cfg(14);
theta_max = cfg(15);

%% Tracking error and sliding variable
e_out = x_scalar-x_ref_scalar;
s_out = v_scalar+lambda*e_out;

sat_s = s_out/phi;
if sat_s > 1.0
    sat_s = 1.0;
elseif sat_s < -1.0
    sat_s = -1.0;
end

%% Normalized 3x3 Gaussian fuzzy basis
z_e = e_out/e_scale;
if z_e > 1.0
    z_e = 1.0;
elseif z_e < -1.0
    z_e = -1.0;
end

z_s = s_out/s_scale;
if z_s > 1.0
    z_s = 1.0;
elseif z_s < -1.0
    z_s = -1.0;
end

mu_e = zeros(3,1);
mu_s = zeros(3,1);
for j = 1:3
    error_distance = (z_e-centers(j))/mf_sigma;
    surface_distance = (z_s-centers(j))/mf_sigma;
    mu_e(j) = exp(-0.5*error_distance*error_distance);
    mu_s(j) = exp(-0.5*surface_distance*surface_distance);
end

w = zeros(9,1);
index = 1;
for p_index = 1:3
    for q_index = 1:3
        w(index) = mu_e(p_index)*mu_s(q_index);
        index = index+1;
    end
end

sum_w = sum(w);
if sum_w <= eps
    xi = ones(9,1)/9.0;
else
    xi = w/sum_w;
end

%% Fuzzy estimate and current command
delta_hat_out = theta.'*xi;

accel_command_out = ...
    g+lambda*v_scalar+delta_hat_out+k_s*sat_s;

x_safe = max(x_scalar, 1e-6);
radicand_out = ...
    (2.0 * m * (x_safe * x_safe) / k) * accel_command_out;

if radicand_out <= 0.0
    i_cmd = 0.0;
else
    i_cmd = sqrt(radicand_out);
end

%% Adaptive law with componentwise projection
theta_dot_raw = gamma*xi*s_out;
theta_dot = theta_dot_raw;

for j = 1:9
    lower_block = ...
        theta(j) <= theta_min && theta_dot_raw(j) < 0.0;
    upper_block = ...
        theta(j) >= theta_max && theta_dot_raw(j) > 0.0;

    if lower_block || upper_block
        theta_dot(j) = 0.0;
        projection_out = 1.0;
    end
end

end
