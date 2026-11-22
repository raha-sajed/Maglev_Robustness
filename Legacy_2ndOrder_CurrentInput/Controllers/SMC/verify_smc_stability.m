function report = verify_smc_stability()
%VERIFY_SMC_STABILITY Formal/numerical verification of the Maglev SMC.
%
% Place this file beside smc_final.mat, then run:
%
%   report = verify_smc_stability();
%
% The script verifies:
%   1) nominal reaching-law consistency,
%   2) Lyapunov decrease,
%   3) theoretical and measured reaching time,
%   4) radicand and actuator feasibility,
%   5) a conservative parametric-uncertainty certificate.
%
% IMPORTANT:
% The uncertainty limits below are preliminary engineering assumptions.
% Confirm them before using the robust-stability result in the report.

clc;
close all;

%% 1. Files and preliminary uncertainty assumptions
results_file = 'smc_final.mat';

unc.mass_fraction = 0.20;      % m_actual in m_nominal*(1 +/- 20%)
unc.k_fraction    = 0.20;      % k_actual in k_nominal*(1 +/- 20%)
unc.g_fraction    = 0.00;      % gravity is treated as known

% State envelope in which the analytical guarantee is requested.
% This is wider than the current nominal trajectory (8--9 mm).
env.x_min = 6e-3;              % m
env.x_max = 10e-3;             % m
env.v_abs_max = 0.05;          % m/s

% Desired strictly positive reaching margin:
% rho_min*eta - d_max >= alpha
alpha = 0.20;                  % m/s^2

numeric_tol = 1e-8;

%% 2. Load the validated nominal SMC result
if ~isfile(results_file)
    error(['File "%s" was not found. Run design_smc.m first or place ', ...
           'verify_smc_stability.m beside smc_final.mat.'], results_file);
end

S = load(results_file);
[p, lambda, eta, phi] = read_controller_data(S);

required_signals = {'t', 'x', 'v', 'i'};
for n = 1:numel(required_signals)
    if ~isfield(S, required_signals{n})
        error('Required signal "%s" is missing from %s.', ...
              required_signals{n}, results_file);
    end
end

t = S.t(:);
x = S.x(:);
v = S.v(:);
i = S.i(:);

if isfield(S, 'e')
    e = S.e(:);
else
    e = x - p.x_ref;
end

if isfield(S, 's')
    s = S.s(:);
else
    s = v + lambda*e;
end

assert_same_length(t, x, v, i, e, s);

if any(diff(t) <= 0)
    error('Time vector must be strictly increasing.');
end

%% 3. Nominal analytical relations
sat_s = sat_unit(s/phi);

% Controller radicand before sqrt and physical-current saturation.
radicand = (p.m*x.^2/p.k) .* ...
           (p.g + lambda*v + eta*sat_s);
i_cmd_reconstructed = sqrt(max(radicand, 0));

if isfield(S, 'i_cmd')
    i_cmd = S.i_cmd(:);
else
    i_cmd = i_cmd_reconstructed;
end

assert_same_length(t, i_cmd);

% From the actual nominal plant and the applied current:
% s_dot = x_ddot + lambda*v.
x_safe = max(x, eps);
s_dot_model = p.g - (p.k/p.m)*(i.^2./x_safe.^2) + lambda*v;
s_dot_target = -eta*sat_s;

V = 0.5*s.^2;
V_dot_model = s.*s_dot_model;
V_dot_target = -eta*s.*sat_s;

outside_layer = abs(s) >= phi;
inside_layer = ~outside_layer;

law_residual = s_dot_model - s_dot_target;
current_reconstruction_error = i_cmd - i_cmd_reconstructed;

nominal.finite_signals = all(isfinite([t; x; v; i; e; s; radicand]));
nominal.positive_gap = all(x > 0);
nominal.min_radicand = min(radicand);
nominal.radicand_pass = nominal.min_radicand >= -numeric_tol;
nominal.max_reaching_law_residual = max(abs(law_residual));
nominal.reaching_law_pass = ...
    nominal.max_reaching_law_residual <= 1e-6;
nominal.max_current_reconstruction_error = ...
    max(abs(current_reconstruction_error));
nominal.current_reconstruction_pass = ...
    nominal.max_current_reconstruction_error <= 1e-8;

nominal.max_V_dot_outside = max_or_nan(V_dot_model(outside_layer));
nominal.max_V_dot_inside = max_or_nan(V_dot_model(inside_layer));
nominal.lyapunov_pass = ...
    all(V_dot_model(outside_layer) <= numeric_tol) && ...
    all(V_dot_model(inside_layer) <= numeric_tol);

nominal.current_command_min = min(i_cmd);
nominal.current_command_max = max(i_cmd);
nominal.applied_current_min = min(i);
nominal.applied_current_max = max(i);
nominal.current_limits_pass = ...
    all(i >= p.current_min - numeric_tol) && ...
    all(i <= p.current_max + numeric_tol);
nominal.command_limits_pass = ...
    all(i_cmd >= p.current_min - numeric_tol) && ...
    all(i_cmd <= p.current_max + numeric_tol);
nominal.saturation_duration = ...
    trapz(t, double(abs(i-i_cmd) > 1e-8));

% Theoretical reaching-time bound outside the boundary layer:
% T_r <= max(0,(|s(0)|-phi)/eta).
nominal.s_initial = s(1);
nominal.s_final = s(end);
nominal.reaching_time_bound = max(0, (abs(s(1))-phi)/eta);
nominal.reaching_time_measured = persistent_entry_time(t, abs(s) <= phi);
nominal.reaching_time_pass = ...
    isfinite(nominal.reaching_time_measured) && ...
    nominal.reaching_time_measured <= ...
    nominal.reaching_time_bound + 5e-4;
nominal.final_layer_pass = abs(s(end)) <= phi;

nominal.overall_pass = ...
    nominal.finite_signals && nominal.positive_gap && ...
    nominal.radicand_pass && nominal.reaching_law_pass && ...
    nominal.current_reconstruction_pass && nominal.lyapunov_pass && ...
    nominal.current_limits_pass && nominal.final_layer_pass && ...
    nominal.reaching_time_pass;

%% 4. Conservative uncertainty certificate
% With nominal control applied to the uncertain plant:
%
%   rho = (k_actual/m_actual)/(k_nominal/m_nominal)
%
%   s_dot = d - rho*eta*sat(s/phi)
%
%   d = g_actual - rho*g_nominal + (1-rho)*lambda*v
%
% Outside the boundary layer:
%
%   V_dot <= -|s|*(rho_min*eta - d_max)
%
% A sufficient reaching condition is rho_min*eta > d_max.

m_values = p.m * [1-unc.mass_fraction, 1+unc.mass_fraction];
k_values = p.k * [1-unc.k_fraction, 1+unc.k_fraction];
g_values = p.g * [1-unc.g_fraction, 1+unc.g_fraction];
v_values = [-env.v_abs_max, env.v_abs_max];

rho_samples = [];
d_samples = [];
corner_rows = [];

for m_actual = m_values
    for k_actual = k_values
        for g_actual = g_values
            for v_corner = v_values
                rho = (k_actual/m_actual)/(p.k/p.m);
                d = g_actual - rho*p.g + ...
                    (1-rho)*lambda*v_corner;
                rho_samples(end+1,1) = rho; %#ok<AGROW>
                d_samples(end+1,1) = d; %#ok<AGROW>
                corner_rows(end+1,:) = ... %#ok<AGROW>
                    [m_actual, k_actual, g_actual, v_corner, rho, d];
            end
        end
    end
end

[d_max, worst_index] = max(abs(d_samples));
rho_min = min(rho_samples);
rho_max = max(rho_samples);
worst_corner = corner_rows(worst_index,:);

robust.rho_min = rho_min;
robust.rho_max = rho_max;
robust.d_max = d_max;
robust.worst_corner.m = worst_corner(1);
robust.worst_corner.k = worst_corner(2);
robust.worst_corner.g = worst_corner(3);
robust.worst_corner.v = worst_corner(4);
robust.worst_corner.rho = worst_corner(5);
robust.worst_corner.d = worst_corner(6);

robust.reaching_margin_current_eta = rho_min*eta - d_max;
robust.current_eta_certificate_pass = ...
    robust.reaching_margin_current_eta > 0;

% Minimum eta that provides the selected strict margin alpha.
robust.eta_required = (d_max + alpha)/rho_min;

% Inside the boundary layer, a conservative ultimate bound is:
% |s| <= phi*d_max/(rho_min*eta).
robust.s_ultimate_bound_current_eta = ...
    phi*d_max/(rho_min*eta);
robust.position_error_ultimate_bound_current_eta = ...
    robust.s_ultimate_bound_current_eta/lambda;

robust.s_ultimate_bound_candidate_eta = ...
    phi*d_max/(rho_min*robust.eta_required);
robust.position_error_ultimate_bound_candidate_eta = ...
    robust.s_ultimate_bound_candidate_eta/lambda;

%% 5. Controller feasibility over the declared state envelope
% The square-root argument requires:
% g + lambda*v + eta*sigma >= 0, sigma in [-1,1].
%
% The worst lower corner is v=-v_abs_max, sigma=-1.
eta_max_from_radicand = p.g - lambda*env.v_abs_max;

% The worst upper-current corner is x=x_max, v=+v_abs_max,
% sigma=+1.
eta_max_from_current = ...
    (p.k/p.m)*(p.current_max^2/env.x_max^2) - ...
    p.g - lambda*env.v_abs_max;

robust.eta_max_from_radicand = eta_max_from_radicand;
robust.eta_max_from_current = eta_max_from_current;
robust.eta_max_feasible = ...
    min(eta_max_from_radicand, eta_max_from_current);

robust.current_eta_feasible = ...
    eta <= robust.eta_max_feasible + numeric_tol;
robust.candidate_eta_feasible = ...
    robust.eta_required <= robust.eta_max_feasible + numeric_tol;

[robust.current_eta_min_radicand_factor, ...
 robust.current_eta_max_command] = ...
    envelope_feasibility(eta, p, lambda, env);

[robust.candidate_eta_min_radicand_factor, ...
 robust.candidate_eta_max_command] = ...
    envelope_feasibility(robust.eta_required, p, lambda, env);

%% 6. Save report and show results
report = struct();
report.generated_at = char(datetime('now', ...
    'Format', 'yyyy-MM-dd HH:mm:ss'));
report.source_file = results_file;
report.nominal_parameters = p;
report.controller.lambda = lambda;
report.controller.eta = eta;
report.controller.phi = phi;
report.uncertainty = unc;
report.envelope = env;
report.alpha = alpha;
report.nominal = nominal;
report.robust = robust;

save('smc_stability_report.mat', 'report');

summary_table = table( ...
    string({'Nominal Lyapunov verification'; ...
            'Current eta robust certificate'; ...
            'Required eta feasible in envelope'}), ...
    string({pass_fail(nominal.overall_pass); ...
            pass_fail(robust.current_eta_certificate_pass); ...
            pass_fail(robust.candidate_eta_feasible)}), ...
    'VariableNames', {'Check', 'Result'});
writetable(summary_table, 'smc_stability_summary.csv');

fprintf('\n=================================================\n');
fprintf('SMC STABILITY AND REACHING VERIFICATION\n');
fprintf('=================================================\n');
fprintf('lambda / eta / phi:       %.9g / %.9g / %.9g\n', ...
        lambda, eta, phi);

fprintf('\nNOMINAL LYAPUNOV CHECK\n');
fprintf('Initial |s|:              %.9e m/s\n', abs(s(1)));
fprintf('Final |s|:                %.9e m/s\n', abs(s(end)));
fprintf('Theoretical reaching max: %.9e s\n', ...
        nominal.reaching_time_bound);
fprintf('Measured reaching time:   %.9e s\n', ...
        nominal.reaching_time_measured);
fprintf('Max reaching-law residual %.9e m/s^2\n', ...
        nominal.max_reaching_law_residual);
fprintf('Maximum Vdot outside:     %.9e\n', ...
        nominal.max_V_dot_outside);
fprintf('Minimum radicand:         %.9e A^2\n', ...
        nominal.min_radicand);
fprintf('Current-command range:    [%.9f, %.9f] A\n', ...
        nominal.current_command_min, nominal.current_command_max);
fprintf('Nominal verification:     %s\n', ...
        pass_fail(nominal.overall_pass));

fprintf('\nDECLARED ROBUSTNESS ENVELOPE\n');
fprintf('Mass uncertainty:         +/- %.3g %%\n', ...
        100*unc.mass_fraction);
fprintf('Magnetic-k uncertainty:   +/- %.3g %%\n', ...
        100*unc.k_fraction);
fprintf('Gravity uncertainty:      +/- %.3g %%\n', ...
        100*unc.g_fraction);
fprintf('Position envelope:        [%.3f, %.3f] mm\n', ...
        1000*env.x_min, 1000*env.x_max);
fprintf('Velocity envelope:        +/- %.6f m/s\n', ...
        env.v_abs_max);
fprintf('rho range:                [%.9f, %.9f]\n', ...
        rho_min, rho_max);
fprintf('d_max:                    %.9f m/s^2\n', d_max);
fprintf('Current eta margin:       %.9f m/s^2\n', ...
        robust.reaching_margin_current_eta);
fprintf('Current eta certificate:  %s\n', ...
        pass_fail(robust.current_eta_certificate_pass));
fprintf('Required eta (alpha=%.3g): %.9f m/s^2\n', ...
        alpha, robust.eta_required);
fprintf('Maximum feasible eta:     %.9f m/s^2\n', ...
        robust.eta_max_feasible);
fprintf('Required eta feasible:    %s\n', ...
        pass_fail(robust.candidate_eta_feasible));

if ~robust.current_eta_certificate_pass
    fprintf(['\nINTERPRETATION: eta = %.6g is nominally valid, but it ', ...
             'does not certify the declared uncertainty envelope.\n'], eta);
end

if ~robust.candidate_eta_feasible
    fprintf(['The eta required by the conservative uncertainty bound ', ...
             'violates the controller feasibility envelope.\n']);
    fprintf(['Do not increase eta blindly. Narrow the certified envelope ', ...
             'or redesign the robust/adaptive law.\n']);
end

fprintf('\nSaved:\n');
fprintf('%s\n', fullfile(pwd, 'smc_stability_report.mat'));
fprintf('%s\n', fullfile(pwd, 'smc_stability_summary.csv'));

%% 7. Verification plots
figure('Name', 'SMC stability verification', 'Color', 'w');
tiledlayout(2,2, 'Padding', 'compact', 'TileSpacing', 'compact');

nexttile;
plot(t, s, 'LineWidth', 1.2); hold on;
yline(phi, '--r', '+phi');
yline(-phi, '--r', '-phi');
grid on;
xlabel('Time (s)');
ylabel('s (m/s)');
title('Sliding variable');

nexttile;
semilogy(t, max(V, eps), 'LineWidth', 1.2);
grid on;
xlabel('Time (s)');
ylabel('V = 0.5s^2');
title('Lyapunov function');

nexttile;
plot(t, V_dot_model, 'LineWidth', 1.1); hold on;
yline(0, '--k');
grid on;
xlabel('Time (s)');
ylabel('V dot');
title('Model-based Lyapunov derivative');

nexttile;
plot(t, law_residual, 'LineWidth', 1.1);
grid on;
xlabel('Time (s)');
ylabel('s dot residual (m/s^2)');
title('Reaching-law consistency');

exportgraphics(gcf, 'smc_stability_verification.png', ...
               'Resolution', 180);

end

%% Local helpers
function [p, lambda, eta, phi] = read_controller_data(S)
    if isfield(S, 'p')
        p = S.p;
    elseif isfield(S, 'smc_final')
        F = S.smc_final;
        p.m = F.m;
        p.g = F.g;
        p.k = F.k;
        p.x0 = F.x0;
        p.i0 = F.i0;
        p.x_ref = F.x_ref;
        p.current_min = F.current_min;
        p.current_max = F.current_max;
    else
        error('Plant parameters were not found in smc_final.mat.');
    end

    if ~isfield(p, 'x_ref')
        if isfield(S, 'smc_final') && isfield(S.smc_final, 'x_ref')
            p.x_ref = S.smc_final.x_ref;
        else
            error('Reference position x_ref was not found.');
        end
    end

    if ~isfield(p, 'current_min')
        p.current_min = 0;
    end
    if ~isfield(p, 'current_max')
        p.current_max = 1;
    end

    if isfield(S, 'lambda')
        lambda = double(S.lambda);
    elseif isfield(S, 'smc')
        lambda = double(S.smc.lambda);
    else
        lambda = double(S.smc_final.lambda);
    end

    if isfield(S, 'eta')
        eta = double(S.eta);
    elseif isfield(S, 'smc')
        eta = double(S.smc.eta);
    else
        eta = double(S.smc_final.eta);
    end

    if isfield(S, 'phi')
        phi = double(S.phi);
    elseif isfield(S, 'smc')
        phi = double(S.smc.phi);
    else
        phi = double(S.smc_final.phi);
    end
end

function y = sat_unit(q)
    y = min(max(q, -1), 1);
end

function assert_same_length(varargin)
    N = numel(varargin{1});
    for k = 2:nargin
        if numel(varargin{k}) ~= N
            error('Loaded signals do not have equal lengths.');
        end
    end
end

function value = max_or_nan(x)
    if isempty(x)
        value = NaN;
    else
        value = max(x);
    end
end

function tr = persistent_entry_time(t, condition)
    % First time after which the condition stays true.
    if ~condition(end)
        tr = NaN;
        return;
    end

    last_false = find(~condition, 1, 'last');
    if isempty(last_false)
        tr = 0;
    elseif last_false == numel(t)
        tr = NaN;
    else
        tr = t(last_false + 1) - t(1);
    end
end

function [minimum_factor, maximum_command] = ...
         envelope_feasibility(eta_test, p, lambda, env)
    minimum_factor = p.g - lambda*env.v_abs_max - eta_test;
    maximum_factor = p.g + lambda*env.v_abs_max + eta_test;

    if maximum_factor < 0
        maximum_command = NaN;
    else
        maximum_command = sqrt( ...
            (p.m*env.x_max^2/p.k)*maximum_factor);
    end
end

function text = pass_fail(condition)
    if condition
        text = 'PASS';
    else
        text = 'FAIL';
    end
end
