%% build_modular_smc_simulink.m
% Builds a clean, modular Simulink model for Cascaded SMC+PI:
%   1. Outer_Loop_Position_SMC  (Sliding surface + Equivalent/Reaching control)
%   2. Inner_Loop_Current_PI    (Pure Simulink blocks + Anti-Windup)
%   3. Quanser_Maglev_Plant     (3 Integrators + MATLAB Function for nonlinear ODE)

clear; clc;

smc_folder = fileparts(mfilename('fullpath'));
run(fullfile(smc_folder, 'setup_smc_simulation.m'));

model_name = 'smc_cascade_simulink_nonlinear';
model_file = fullfile(smc_folder, [model_name '.slx']);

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
%  1. SUBSYSTEM: Outer_Loop_Position_SMC
%  ========================================================================
outer_sub = [model_name '/Outer_Loop_Position_SMC'];
add_block('simulink/Ports & Subsystems/Subsystem', outer_sub);
delete_line(outer_sub, 'In1/1', 'Out1/1');
delete_block([outer_sub '/In1']);
delete_block([outer_sub '/Out1']);

add_block('simulink/Sources/In1',  [outer_sub '/x_ref'], 'Port', '1');
add_block('simulink/Sources/In1',  [outer_sub '/x'],     'Port', '2');
add_block('simulink/Sources/In1',  [outer_sub '/v'],     'Port', '3');
add_block('simulink/Sinks/Out1',   [outer_sub '/i_ref'], 'Port', '1');
add_block('simulink/Sinks/Out1',   [outer_sub '/e_pos'], 'Port', '2');
add_block('simulink/Sinks/Out1',   [outer_sub '/s_var'], 'Port', '3');
add_block('simulink/Sinks/Out1',   [outer_sub '/i_cmd'], 'Port', '4');

smc_mf = [outer_sub '/SMC_Law'];
add_block('simulink/User-Defined Functions/MATLAB Function', smc_mf);

rt = sfroot;
em_smc = rt.find('-isa', 'Stateflow.EMChart', 'Path', smc_mf);
em_smc.Script = sprintf([ ...
    'function [i_ref, e, s, i_cmd] = SMC_Law(x_ref, x, v)\n' ...
    '%% Outer-loop SMC position controller for 3rd-order Quanser MAGLEV\n' ...
    'm      = %.10g;\n' ...
    'g      = %.10g;\n' ...
    'k      = %.10g;\n' ...
    'lambda = %.10g;\n' ...
    'eta    = %.10g;\n' ...
    'phi    = %.10g;\n' ...
    'i_min  = %.10g;\n' ...
    'i_max  = %.10g;\n\n' ...
    'pos   = max(x, 1e-5);\n' ...
    'e     = double(x - x_ref);\n' ...
    's     = double(v + lambda * e);\n' ...
    'sat_s = min(max(s / phi, -1.0), 1.0);\n\n' ...
    'radicand = (2.0 * m * pos^2 / k) * (g + lambda * v + eta * sat_s);\n' ...
    'i_cmd    = double(sqrt(max(radicand, 0.0)));\n' ...
    'i_ref    = double(min(max(i_cmd, i_min), i_max));\n' ...
    'end\n'], params.m, params.g, params.k, lambda, eta, phi, current_min, current_max);

add_line(outer_sub, 'x_ref/1', 'SMC_Law/1');
add_line(outer_sub, 'x/1',     'SMC_Law/2');
add_line(outer_sub, 'v/1',     'SMC_Law/3');

add_line(outer_sub, 'SMC_Law/1', 'i_ref/1');
add_line(outer_sub, 'SMC_Law/2', 'e_pos/1');
add_line(outer_sub, 'SMC_Law/3', 's_var/1');
add_line(outer_sub, 'SMC_Law/4', 'i_cmd/1');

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

add_line(model_name, 'x_ref/1',                   'Outer_Loop_Position_SMC/1');
add_line(model_name, 'Outer_Loop_Position_SMC/1', 'Inner_Loop_Current_PI/1');
add_line(model_name, 'Inner_Loop_Current_PI/1',   'Quanser_Maglev_Plant/1');

% Feedback loops: current i_coil, position x, and velocity v
add_line(model_name, 'Quanser_Maglev_Plant/3', 'Inner_Loop_Current_PI/2');
add_line(model_name, 'Quanser_Maglev_Plant/1', 'Outer_Loop_Position_SMC/2');
add_line(model_name, 'Quanser_Maglev_Plant/2', 'Outer_Loop_Position_SMC/3');

% To Workspace logging blocks (compatible with analyze_smc_nonlinear.m)
outs = {'x_out', 'v_out', 'i_out', 'ir_out', 'v_vol_out', 'e_out', 's_out', 'i_cmd_out'};
for idx = 1:numel(outs)
    add_block('simulink/Sinks/To Workspace', [model_name '/' outs{idx}], ...
        'VariableName', outs{idx}, 'SaveFormat', 'Timeseries');
end

add_line(model_name, 'Quanser_Maglev_Plant/1',    'x_out/1');
add_line(model_name, 'Quanser_Maglev_Plant/2',    'v_out/1');
add_line(model_name, 'Quanser_Maglev_Plant/3',    'i_out/1');
add_line(model_name, 'Outer_Loop_Position_SMC/1', 'ir_out/1');
add_line(model_name, 'Inner_Loop_Current_PI/1',   'v_vol_out/1');
add_line(model_name, 'Outer_Loop_Position_SMC/2', 'e_out/1');
add_line(model_name, 'Outer_Loop_Position_SMC/3', 's_out/1');
add_line(model_name, 'Outer_Loop_Position_SMC/4', 'i_cmd_out/1');

Simulink.BlockDiagram.arrangeSystem(model_name);
save_system(model_name, model_file);
fprintf('Modular SMC Simulink model successfully created:\n%s\n', model_file);