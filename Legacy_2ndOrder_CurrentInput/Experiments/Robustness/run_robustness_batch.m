function results = run_robustness_batch( ...
    project_root, robustness_folder, cfg, ...
    scenarios, controllers, incremental_filename)
%RUN_ROBUSTNESS_BATCH Execute controller/scenario combinations.

number_of_runs = height(scenarios)*numel(controllers);
rows(number_of_runs,1) = empty_result_row();
row_index = 0;

incremental_file = fullfile( ...
    robustness_folder, incremental_filename);
if is_absolute_path(incremental_filename)
    incremental_file = incremental_filename;
end

for controller_index = 1:numel(controllers)
    controller = controllers(controller_index);

    for scenario_index = 1:height(scenarios)
        row_index = row_index + 1;
        scenario = scenarios(scenario_index,:);

        fprintf('\n[%d/%d] %s | %s\n', ...
            row_index, number_of_runs, controller, ...
            string(scenario.ScenarioID));

        start_timer = tic;

        try
            [simulation_input, model_name] = ...
                make_controller_sim_input( ...
                controller, scenario, ...
                project_root, robustness_folder, cfg);

            simulation_output = sim(simulation_input);

            row = calculate_common_metrics( ...
                simulation_output, controller, ...
                scenario, cfg);

            if string(scenario.Stage) == "disturbance"
                row = calculate_disturbance_metrics(row, simulation_output, scenario, cfg);
            end
            if string(scenario.Stage) == "disturbance"
                trace_folder = fileparts(incremental_file);
                if isfield(cfg,'output') && isfield(cfg.output,'trace_folder')
                    trace_folder = cfg.output.trace_folder;
                end
                trace_file = fullfile(trace_folder, ...
                    char(controller+"_"+string(scenario.ScenarioID)+".mat"));
                save(trace_file,'simulation_output','scenario','cfg','-v7.3');
            end
            row.Runtime_s = toc(start_timer);
            row.SimulationPass = true;
            if row.CommonGatePass
                row.Status = "PASS";
            else
                row.Status = "FAIL";
            end
            row.ErrorMessage = "";

            fprintf(['  completed: gate=%s, SSE=%.6g mm, ', ...
                'Imax=%.6g A\n'], ...
                pass_text(row.CommonGatePass), ...
                row.SteadyError_mm, row.MaxCurrent_A);

            if bdIsLoaded(model_name)
                close_system(model_name, 0);
            end

        catch ME
            if exist('model_name','var') && bdIsLoaded(model_name)
                close_system(model_name,0);
            end
            row = empty_result_row();
            row.Controller = controller;
            row.ScenarioNumber = scenario.ScenarioNumber;
            row.ScenarioID = string(scenario.ScenarioID);
            row.Stage = string(scenario.Stage);
            row.Severity = string(scenario.Severity);
            row.MassScale = scenario.MassScale;
            row.KScale = scenario.KScale;
            row.MassActual_kg = scenario.MassActual_kg;
            row.KActual = scenario.KActual;
            row.Runtime_s = toc(start_timer);
            row.SimulationPass = false;
            row.CommonGatePass = false;
            row.Status = "ERROR";
            row.FailureReason = "ExecutionOrLoggingError";
            row.ErrorMessage = string(getReport( ...
                ME, 'basic', 'hyperlinks', 'off'));

            fprintf('  ERROR: %s\n', ME.message);
        end

        row.DisturbanceMode = scenario.DisturbanceMode;
        row.DisturbanceAmplitude_N = scenario.DisturbanceAmplitude_N;
        row.DisturbanceStart_s = scenario.DisturbanceStart_s;
        row.DisturbanceEnd_s = scenario.DisturbanceEnd_s;
        row.DisturbanceFrequency_Hz = scenario.DisturbanceFrequency_Hz;
        rows(row_index) = row;
        partial_results = struct2table(rows(1:row_index));
        writetable(partial_results, incremental_file);
    end
end

results = struct2table(rows);

end

function text = pass_text(value)
if value
    text = 'PASS';
else
    text = 'FAIL';
end
end

function value = is_absolute_path(filename)
filename = char(filename);
value = startsWith(filename,filesep) || ...
    ~isempty(regexp(filename,'^[A-Za-z]:[\\/]','once'));
end
