%% build_modular_afsmc_simulink.m
% Builds a clean, modular Simulink model for Cascaded AFSMC+PI:
%   1. Outer_Loop_Position_AFSMC (3x3 Gaussian TSK Fuzzy-SMC + 9-state Theta Integrator)
%   2. Inner_Loop_Current_PI     (Pure Simulink blocks + Anti-Windup)
%   3. Quanser_Maglev_Plant      (3 Integrators + MATLAB Function for nonlinear ODE)

clear; clc;

afsmc_folder = fileparts(mfilename('fullpath'));
run(fullfile(afsmc_folder, 'setup_afsmc_simulation.m'));

model_name = 'afsmc_cascade_simulink_nonlinear';
model_file = fullfile(afsmc_folder, [model_name '.slx']);

if bdIsLoaded(model_name)
    close_system(model_name, 0);
end
if isfile(model_file)
    delete(model_file);
end

new_system(model_name);
open_system(model_name);

% High-precision ODE45 solver settings matching ode45 validation
set_param(model_name, ...
    'SolverType', 'Variable-step', ...
    'Solver', 'ode45', ...
    'StartTime', '0', ...
    'StopTime', '2', ...
    'MaxStep', '1e-3', ...
    'RelTol', '1e-8', ...
    'AbsTol', '1e-10');

%% ========================================================================
%  1. SUBSYSTEM: Outer_Loop_Position_AFSMC
%  ========================================================================
outer_sub = [model_name '/Outer_Loop_Position_AFSMC'];
add_block('simulink/Ports & Subsystems/Subsystem', outer_sub);
delete_line(outer_sub, 'In1/1', 'Out1/1');
delete_block([outer_sub '/In1']);
delete_block([outer_sub '/Out1']);

add_block('simulink/Sources/In1',  [outer_sub '/x_ref'],      'Port', '1');
add_block('simulink/Sources/In1',  [outer_sub '/x'],          'Port', '2');
add_block('simulink/Sources/In1',  [outer_sub '/v'],          'Port', '3');
add_block('simulink/Sinks/Out1',   [outer_sub '/i_ref'],      'Port', '1');
add_block('simulink/Sinks/Out1',   [outer_sub '/e_pos'],      'Port', '2');
add_block('simulink/Sinks/Out1',   [outer_sub '/s_var'],      'Port', '3');
add_block('simulink/Sinks/Out1',   [outer_sub '/delta_hat'],  'Port', '4');
add_block('simulink/Sinks/Out1',   [outer_sub '/theta_hat'],  'Port', '5');
add_block('simulink/Sinks/Out1',   [outer_sub '/projection'], 'Port', '6');

add_block('simulink/Sources/Constant', [outer_sub '/cfg_const'], 'Value', 'afsmc_cfg');
add_block('simulink/Continuous/Integrator', [outer_sub '/Int_Theta'], ...
    'InitialCondition', 'theta_initial');
add_block('simulink/Discontinuities/Saturation', [outer_sub '/Sat_I'], ...
    'UpperLimit', 'current_max', 'LowerLimit', 'current_min');

af_mf = [outer_sub '/AFSMC_Law'];
add_block('simulink/User-Defined Functions/MATLAB Function', af_mf);

rt = sfroot;
em_af = rt.find('-isa', 'Stateflow.EMChart', 'Path', af_mf);
em_af.Script = [ ...
    'function [i_cmd, s_out, e_out, delta_hat_out, theta_dot, projection_out] = AFSMC_Law(x, v, x_ref, theta_hat, cfg)' newline ...
    '%% Calls the standardized afsmc_controller_simulink.m (with 2*m factor)' newline ...
    '[i_cmd, s_out, e_out, delta_hat_out, theta_dot, ~, ~, projection_out] = ...' newline ...
    '    afsmc_controller_simulink(x, v, x_ref, theta_hat, cfg);' newline ...
    'end' newline];

add_line(outer_sub, 'x/1',         'AFSMC_Law/1');
add_line(outer_sub, 'v/1',         'AFSMC_Law/2');
add_line(outer_sub, 'x_ref/1',     'AFSMC_Law/3');
add_line(outer_sub, 'Int_Theta/1', 'AFSMC_Law/4');
add_line(outer_sub, 'cfg_const/1', 'AFSMC_Law/5');

add_line(outer_sub, 'AFSMC_Law/1', 'Sat_I/1');
add_line(outer_sub, 'Sat_I/1',     'i_ref/1');
add_line(outer_sub, 'AFSMC_Law/3', 'e_pos/1');
add_line(outer_sub, 'AFSMC_Law/2', 's_var/1');
add_line(outer_sub, 'AFSMC_Law/4', 'delta_hat/1');
add_line(outer_sub, 'AFSMC_Law/5', 'Int_Theta/1');
add_line(outer_sub, 'Int_Theta/1', 'theta_hat/1');
add_line(outer_sub, 'AFSMC_Law/6', 'projection/1');

Simulink.BlockDiagram.arrangeSystem(outer_sub);

%% ========================================================================
%  2. SUBSYSTEM: Inner_Loop_Current_PI (Pure Simulink Blocks)
%  ========================================================================
inner_sub = [model_name '/Inner_Loop_Current_PI'];
add_block('simulink/Ports & Subsystems/Subsystem', inner_sub);
delete_line(inner_sub, 'In1/1', 'Out1/1');
delete_block([inner_sub '/In1']);
delete_block([inner_sub '/Out1']);

add_block('simulink/Sources/In1', [inner_sub '/i_ref'],  'Port', '1');
add_block('simulink/Sources/In1', [inner_sub '/i_coil'], 'Port', '2');
add_block('simulink/Sinks/Out1',  [inner_sub '/v_coil'], 'Port', '1');

add_block('simulink/Math Operations/Sum', [inner_sub '/Sum_ei'], 'Inputs', '+-');
add_line(inner_sub, 'i_ref/1',  'Sum_ei/1');
add_line(inner_sub, 'i_coil/1', 'Sum_ei/2');

add_block('simulink/Math Operations/Gain', [inner_sub '/kpe'], 'Gain', 'kpe');
add_block('simulink/Math Operations/Gain', [inner_sub '/kie'], 'Gain', 'kie');
add_block('simulink/Math Operations/Sum',  [inner_sub '/Sum_awi'], 'Inputs', '++');
add_block('simulink/Continuous/Integrator', [inner_sub '/Int_PI'], 'InitialCondition', '0');

add_line(inner_sub, 'Sum_ei/1',  'kpe/1');
add_line(inner_sub, 'Sum_ei/1',  'kie/1');
add_line(inner_sub, 'kie/1',     'Sum_awi/1');
add_line(inner_sub, 'Sum_awi/1', 'Int_PI/1');

add_block('simulink/Sources/Constant',    [inner_sub '/v0_ff'], 'Value', 'params.v0');
add_block('simulink/Math Operations/Sum', [inner_sub '/Sum_v'], 'Inputs', '+++');
add_block('simulink/Discontinuities/Saturation', [inner_sub '/Sat_V'], ...
    'UpperLimit', 'voltage_max', 'LowerLimit', 'voltage_min');

add_line(inner_sub, 'v0_ff/1',  'Sum_v/1');
add_line(inner_sub, 'kpe/1',    'Sum_v/2');
add_line(inner_sub, 'Int_PI/1', 'Sum_v/3');
add_line(inner_sub, 'Sum_v/1',  'Sat_V/1');
add_line(inner_sub, 'Sat_V/1',  'v_coil/1');

add_block('simulink/Math Operations/Sum',  [inner_sub '/Sum_vsat'], 'Inputs', '+-');
add_block('simulink/Math Operations/Gain', [inner_sub '/Kbi'], 'Gain', 'Kbi');
add_line(inner_sub, 'Sat_V/1',    'Sum_vsat/1');
add_line(inner_sub, 'Sum_v/1',    'Sum_vsat/2');
add_line(inner_sub, 'Sum_vsat/1', 'Kbi/1');
add_line(inner_sub, 'Kbi/1',      'Sum_awi/2');

Simulink.BlockDiagram.arrangeSystem(inner_sub);

%% ========================================================================
%  3. SUBSYSTEM: Quanser_Maglev_Plant (3 Integrators + MATLAB Function)
%  ========================================================================
plant_sub = [model_name '/Quanser_Maglev_Plant'];
add_block('simulink/Ports & Subsystems/Subsystem', plant_sub);
delete_line(plant_sub, 'In1/1', 'Out1/1');
delete_block([plant_sub '/In1']);
delete_block([plant_sub '/Out1']);

add_block('simulink/Sources/In1', [plant_sub '/v_coil'], 'Port', '1');
add_block('simulink/Sinks/Out1',  [plant_sub '/x'],      'Port', '1');
add_block('simulink/Sinks/Out1',  [plant_sub '/v'],      'Port', '2');
add_block('simulink/Sinks/Out1',  [plant_sub '/i_coil'], 'Port', '3');

add_block('simulink/Continuous/Integrator', [plant_sub '/Int_x'], 'InitialCondition', 'x_pos_init');
add_block('simulink/Continuous/Integrator', [plant_sub '/Int_v'], 'InitialCondition', 'v_init');
add_block('simulink/Continuous/Integrator', [plant_sub '/Int_i'], 'InitialCondition', 'i_init');

mf_path = [plant_sub '/Maglev_Dynamics'];
add_block('simulink/User-Defined Functions/MATLAB Function', mf_path);

em_plant = rt.find('-isa', 'Stateflow.EMChart', 'Path', mf_path);
em_plant.Script = sprintf([ ...
    'function [dx, dv, di] = Maglev_Dynamics(x, v, i_coil, v_coil)\n' ...
    '%% Nonlinear 3rd-order Quanser MAGLEV plant (with variable inductance)\n' ...
    'm  = %.10g;\n' ...
    'g  = %.10g;\n' ...
    'k  = %.10g;\n' ...
    'L  = %.10g;\n' ...
    'R  = %.10g;\n' ...
    'Rs = %.10g;\n\n' ...
    'pos   = max(x, 1e-5);\n' ...
    'L_eff = L + k / pos;\n' ...
    'dx    = double(v);\n' ...
    'dv    = double(g - (k / (2 * m)) * (i_coil^2 / pos^2));\n' ...
    'di    = double((-(R + Rs) * i_coil + (k / L) * (v / pos^2) * i_coil + v_coil) / L_eff);\n' ...
    'end\n'], params.m, params.g, params.k, params.L, params.R, params.Rs);

add_line(plant_sub, 'Maglev_Dynamics/1', 'Int_x/1');
add_line(plant_sub, 'Maglev_Dynamics/2', 'Int_v/1');
add_line(plant_sub, 'Maglev_Dynamics/3', 'Int_i/1');

add_line(plant_sub, 'Int_x/1',  'Maglev_Dynamics/1');
add_line(plant_sub, 'Int_v/1',  'Maglev_Dynamics/2');
add_line(plant_sub, 'Int_i/1',  'Maglev_Dynamics/3');
add_line(plant_sub, 'v_coil/1', 'Maglev_Dynamics/4');

add_line(plant_sub, 'Int_x/1', 'x/1');
add_line(plant_sub, 'Int_v/1', 'v/1');
add_line(plant_sub, 'Int_i/1', 'i_coil/1');

Simulink.BlockDiagram.arrangeSystem(plant_sub);

%% ========================================================================
%  4. TOP-LEVEL CONNECTIONS & LOGGING
%  ========================================================================
add_block('simulink/Sources/Constant', [model_name '/x_ref'], 'Value', 'params.x0');

add_line(model_name, 'x_ref/1',                     'Outer_Loop_Position_AFSMC/1');
add_line(model_name, 'Outer_Loop_Position_AFSMC/1', 'Inner_Loop_Current_PI/1');
add_line(model_name, 'Inner_Loop_Current_PI/1',     'Quanser_Maglev_Plant/1');

add_line(model_name, 'Quanser_Maglev_Plant/3', 'Inner_Loop_Current_PI/2');
add_line(model_name, 'Quanser_Maglev_Plant/1', 'Outer_Loop_Position_AFSMC/2');
add_line(model_name, 'Quanser_Maglev_Plant/2', 'Outer_Loop_Position_AFSMC/3');

outs = {'x_out', 'v_out', 'i_out', 'ir_out', 'v_vol_out', ...
        'e_out', 's_out', 'delta_hat_out', 'theta_hat_out', 'projection_out'};
for idx = 1:numel(outs)
    add_block('simulink/Sinks/To Workspace', [model_name '/' outs{idx}], ...
        'VariableName', outs{idx}, 'SaveFormat', 'Timeseries');
end

add_line(model_name, 'Quanser_Maglev_Plant/1',      'x_out/1');
add_line(model_name, 'Quanser_Maglev_Plant/2',      'v_out/1');
add_line(model_name, 'Quanser_Maglev_Plant/3',      'i_out/1');
add_line(model_name, 'Outer_Loop_Position_AFSMC/1', 'ir_out/1');
add_line(model_name, 'Inner_Loop_Current_PI/1',     'v_vol_out/1');
add_line(model_name, 'Outer_Loop_Position_AFSMC/2', 'e_out/1');
add_line(model_name, 'Outer_Loop_Position_AFSMC/3', 's_out/1');
add_line(model_name, 'Outer_Loop_Position_AFSMC/4', 'delta_hat_out/1');
add_line(model_name, 'Outer_Loop_Position_AFSMC/5', 'theta_hat_out/1');
add_line(model_name, 'Outer_Loop_Position_AFSMC/6', 'projection_out/1');

Simulink.BlockDiagram.arrangeSystem(model_name);
save_system(model_name, model_file);
fprintf('Modular AFSMC Simulink model successfully created:\n%s\n', model_file);