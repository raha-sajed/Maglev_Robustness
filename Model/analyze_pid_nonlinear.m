%% analyze_pid_nonlinear.m
% Analyze nonlinear PID Simulink response

clc;

% Reference value
x_ref = params.x0;

% Extract position signal
t = out.x_out.Time;
x = out.x_out.Data;

% Extract current signal
i = out.i_out.Data;

% Extract error signal
e = out.e_out.Data;

% Extract velocity signal, optional
v = out.v_out.Data;

% Make sure vectors are column vectors
t = t(:);
x = x(:);
i = i(:);
e = e(:);
v = v(:);

%% Step response information
% Since the output moves from x_initial to x_ref, use yinit and yfinal.
x_initial = x(1);
x_final_target = x_ref;

info_x = stepinfo(x, t, x_final_target, x_initial);

%% Steady-state values
x_ss = mean(x(end-20:end));
e_ss = x_ref - x_ss;
i_ss = mean(i(end-20:end));

%% Overshoot calculation
% For a downward step from 9 mm to 8 mm, MATLAB stepinfo handles this if
% yinit and yfinal are provided.
overshoot = info_x.Overshoot;
settling_time = info_x.SettlingTime;
rise_time = info_x.RiseTime;

%% Current limits
i_max = max(i);
i_min = min(i);

x_max = max(x);
x_min = min(x);

initial_upper_excursion = max(0, x_max - x(1));
undershoot_below_ref = max(0, x_ref - x_min);

fprintf('\n--- Position limits ---\n');
fprintf('Maximum position:       %.6f m (%.4f mm)\n', ...
    x_max, x_max*1000);

fprintf('Minimum position:       %.6f m (%.4f mm)\n', ...
    x_min, x_min*1000);

fprintf('Excursion above initial: %.6e m (%.4f mm)\n', ...
    initial_upper_excursion, initial_upper_excursion*1000);

fprintf('Excursion below target:  %.6e m (%.4f mm)\n', ...
    undershoot_below_ref, undershoot_below_ref*1000);

%% Display results
fprintf('\n===== Nonlinear PID Performance =====\n');
fprintf('Initial position:      %.6f m  (%.3f mm)\n', x_initial, x_initial*1000);
fprintf('Reference position:    %.6f m  (%.3f mm)\n', x_ref, x_ref*1000);
fprintf('Steady-state position: %.6f m  (%.3f mm)\n', x_ss, x_ss*1000);
fprintf('Steady-state error:    %.6e m  (%.6f mm)\n', e_ss, e_ss*1000);

fprintf('\n--- Time-domain metrics ---\n');
fprintf('Rise time:             %.6f s\n', rise_time);
fprintf('Settling time:         %.6f s\n', settling_time);
fprintf('Overshoot:             %.2f %%\n', overshoot);

fprintf('\n--- Control current ---\n');
fprintf('Steady-state current:  %.6f A\n', i_ss);
fprintf('Maximum current:       %.6f A\n', i_max);
fprintf('Minimum current:       %.6f A\n', i_min);

%% Plot clean results
figure('Name','Nonlinear PID Performance','NumberTitle','off');

subplot(3,1,1);
plot(t, x*1000, 'LineWidth', 1.5); hold on;
yline(x_ref*1000, '--r', 'Reference');
grid on;
ylabel('Position (mm)');
title('Nonlinear Maglev Response with PID Controller');

subplot(3,1,2);
plot(t, e*1000, 'LineWidth', 1.5);
grid on;
ylabel('Error (mm)');

subplot(3,1,3);
plot(t, i, 'LineWidth', 1.5);
grid on;
ylabel('Current (A)');
xlabel('Time (s)');