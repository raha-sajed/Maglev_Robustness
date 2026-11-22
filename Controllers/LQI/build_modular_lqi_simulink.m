%% build_modular_lqi_simulink.m
% Builds a clean, modular Simulink model for Cascaded LQI+PI:
%   1. Outer_Loop_Position_LQI  (Pure Simulink blocks + Anti-Windup)
%   2. Inner_Loop_Current_PI    (Pure Simulink blocks + Anti-Windup)
%   3. Quanser_Maglev_Plant     (3 Integrators + MATLAB Function for nonlinear ODE)

clear; clc;

lqi_folder = fileparts(mfilename('fullpath'));
run(fullfile(lqi_folder, 'setup_lqi_simulation.m'));

model_name = 'lqi_cascade_simulink_nonlinear';
model_file = fullfile(lqi_folder, [model_name '.slx']);

if bdIsLoaded(model_name)
    close_system(model_name, 0);
end
if isfile(model_file)
    delete(model_file);
end

new_system(model_name);
open_system(model_name);

% Standardized ODE45 solver settings matching project benchmark
set_param(model_name, ...
    'SolverType', 'Variable-step', ...
    'Solver', 'ode45', ...
    'StartTime', '0', ...
    'StopTime', '2', ...
    'MaxStep', '1e-3', ...
    'RelTol', '1e-3', ...
    'AbsTol', 'auto');

%% ========================================================================
%  1. SUBSYSTEM: Outer_Loop_Position_LQI (Pure Simulink Blocks)
%  ========================================================================
outer_sub = [model_name '/Outer_Loop_Position_LQI'];
add_block('simulink/Ports & Subsystems/Subsystem', outer_sub);
delete_line(outer_sub, 'In1/1', 'Out1/1');
delete_block([outer_sub '/In1']);
delete_block([outer_sub '/Out1']);

% Ports
add_block('simulink/Sources/In1',  [outer_sub '/x_ref'], 'Port', '1');
add_block('simulink/Sources/In1',  [outer_sub '/x'],     'Port', '2');
add_block('simulink/Sources/In1',  [outer_sub '/v'],     'Port', '3');
add_block('simulink/Sinks/Out1',   [outer_sub '/i_ref'], 'Port', '1');
add_block('simulink/Sinks/Out1',   [outer_sub '/e_pos'], 'Port', '2');
add_block('simulink/Sinks/Out1',   [outer_sub '/z_pos'], 'Port', '3');

% Tracking error e = x - x_ref (matches z_dot = x - x_ref convention)
add_block('simulink/Math Operations/Sum', [outer_sub '/Sum_e'], 'Inputs', '+-');
add_line(outer_sub, 'x/1',     'Sum_e/1');
add_line(outer_sub, 'x_ref/1', 'Sum_e/2');
add_line(outer_sub, 'Sum_e/1', 'e_pos/1');

% Position perturbation dx = x - x0
add_block('simulink/Sources/Constant',    [outer_sub '/x0_const'], 'Value', 'params.x0');
add_block('simulink/Math Operations/Sum', [outer_sub '/Sum_dx'],   'Inputs', '+-');
add_line(outer_sub, 'x/1',        'Sum_dx/1');
add_line(outer_sub, 'x0_const/1', 'Sum_dx/2');

% Integral state z_dot = x - x_ref
add_block('simulink/Continuous/Integrator', [outer_sub '/Int_z'], 'InitialCondition', '0');
add_line(outer_sub, 'Sum_e/1', 'Int_z/1');
add_line(outer_sub, 'Int_z/1', 'z_pos/1');

% State-feedback gains: delta_i = -K1*dx - K2*v - K3*z
add_block('simulink/Math Operations/Gain', [outer_sub '/Gain_K1'], 'Gain', '-K1');
add_block('simulink/Math Operations/Gain', [outer_sub '/Gain_K2'], 'Gain', '-K2');
add_block('simulink/Math Operations/Gain', [outer_sub '/Gain_K3'], 'Gain', '-K3');

add_line(outer_sub, 'Sum_dx/1', 'Gain_K1/1');
add_line(outer_sub, 'v/1',      'Gain_K2/1');
add_line(outer_sub, 'Int_z/1',  'Gain_K3/1');

% Anti-windup integrator state int_lqi
add_block('simulink/Continuous/Integrator', [outer_sub '/Int_AW'], 'InitialCondition', '0');

% Sum feedforward I0 + (-K1*dx) + (-K2*v) + (-K3*z) + int_lqi
add_block('simulink/Sources/Constant',    [outer_sub '/i0_ff'], 'Value', 'params.i0');
add_block('simulink/Math Operations/Sum', [outer_sub '/Sum_u'], 'Inputs', '+++++');

add_line(outer_sub, 'i0_ff/1',   'Sum_u/1');
add_line(outer_sub, 'Gain_K1/1', 'Sum_u/2');
add_line(outer_sub, 'Gain_K2/1', 'Sum_u/3');
add_line(outer_sub, 'Gain_K3/1', 'Sum_u/4');
add_line(outer_sub, 'Int_AW/1',  'Sum_u/5');

% Current Saturation + Back-Calculation Anti-Windup
add_block('simulink/Discontinuities/Saturation', [outer_sub '/Sat_I'], ...
    'UpperLimit', 'current_max', 'LowerLimit', 'current_min');
add_block('simulink/Math Operations/Sum',  [outer_sub '/Sum_sat'], 'Inputs', '+-');
add_block('simulink/Math Operations/Gain', [outer_sub '/Kb_lqi'],  'Gain', 'Kb_lqi');

add_line(outer_sub, 'Sum_u/1',   'Sat_I/1');
add_line(outer_sub, 'Sat_I/1',   'i_ref/1');
add_line(outer_sub, 'Sat_I/1',   'Sum_sat/1');
add_line(outer_sub, 'Sum_u/1',   'Sum_sat/2');
add_line(outer_sub, 'Sum_sat/1', 'Kb_lqi/1');
add_line(outer_sub, 'Kb_lqi/1',  'Int_AW/1');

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

rt = sfroot;
em = rt.find('-isa', 'Stateflow.EMChart', 'Path', mf_path);
em.Script = sprintf([ ...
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

add_line(model_name, 'x_ref/1',                   'Outer_Loop_Position_LQI/1');
add_line(model_name, 'Outer_Loop_Position_LQI/1', 'Inner_Loop_Current_PI/1');
add_line(model_name, 'Inner_Loop_Current_PI/1',   'Quanser_Maglev_Plant/1');

% Feedback loops: current i_coil, position x, and velocity v
add_line(model_name, 'Quanser_Maglev_Plant/3', 'Inner_Loop_Current_PI/2');
add_line(model_name, 'Quanser_Maglev_Plant/1', 'Outer_Loop_Position_LQI/2');
add_line(model_name, 'Quanser_Maglev_Plant/2', 'Outer_Loop_Position_LQI/3');

% To Workspace logging blocks (compatible with analyze_lqi_nonlinear.m)
outs = {'x_out', 'v_out', 'i_out', 'ir_out', 'v_vol_out', 'e_out', 'z_out'};
for idx = 1:numel(outs)
    add_block('simulink/Sinks/To Workspace', [model_name '/' outs{idx}], ...
        'VariableName', outs{idx}, 'SaveFormat', 'Timeseries');
end

add_line(model_name, 'Quanser_Maglev_Plant/1',    'x_out/1');
add_line(model_name, 'Quanser_Maglev_Plant/2',    'v_out/1');
add_line(model_name, 'Quanser_Maglev_Plant/3',    'i_out/1');
add_line(model_name, 'Outer_Loop_Position_LQI/1', 'ir_out/1');
add_line(model_name, 'Inner_Loop_Current_PI/1',   'v_vol_out/1');
add_line(model_name, 'Outer_Loop_Position_LQI/2', 'e_out/1');
add_line(model_name, 'Outer_Loop_Position_LQI/3', 'z_out/1');

Simulink.BlockDiagram.arrangeSystem(model_name);
save_system(model_name, model_file);
fprintf('Modular LQI Simulink model successfully created:\n%s\n', model_file);