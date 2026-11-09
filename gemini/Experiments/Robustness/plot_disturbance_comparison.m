function review = plot_disturbance_comparison(baseline_folder)
%PLOT_DISTURBANCE_COMPARISON Plot retained force tests without new simulations.
%   review = plot_disturbance_comparison() reads nominal_force_v1/run_001.
%   An optional baseline_folder selects another completed disturbance run.
%   Six 10%-weight cases are exported with identical controller colors,
%   time limits and panel scales. Raw traces and result tables are unchanged.
%   Main plots show force, signed error and applied current. Separate detail
%   plots clip absolute errors below 1e-6 mm for log-scale display only.

folder = fileparts(mfilename('fullpath'));
root = fileparts(fileparts(folder));
if nargin < 1
    baseline_folder = fullfile(root,'Results','Disturbance','nominal_force_v1','run_001');
end
baseline_folder = char(baseline_folder);
D = load(fullfile(baseline_folder,'campaign.mat'),'campaign');
assert(D.campaign.completed && D.campaign.nominal_gate_pass, ...
    'Select a completed campaign with passing nominal checks.');
results = readtable(fullfile(baseline_folder,'all_results.csv'),'TextType','string');
scenarios = readtable(fullfile(baseline_folder,'scenarios.csv'),'TextType','string');
cfg = D.campaign.cfg;
scenarios = scenarios(abs(abs(scenarios.DisturbanceAmplitude_N)/ ...
    (cfg.nominal.m*cfg.nominal.g)-0.10)<1e-12,:);
assert(height(scenarios)==6 && numel(unique(scenarios.ScenarioID))==6, ...
    'Expected six unique 10%%-weight scenarios.');
controllers = ["PID";"LQI";"SMC";"AFSMC"];
colors = [0.000 0.447 0.741;0.850 0.325 0.098; ...
    0.200 0.600 0.250;0.494 0.184 0.556];
traces = cell(6,4); measurements = cell(24,1); index = 0;
peak_limit = 0;
current_limits = [Inf,-Inf];
for s = 1:6
    for c = 1:4
        scenario_id = scenarios.ScenarioID(s);
        mask = results.Controller==controllers(c) & results.ScenarioID==scenario_id;
        assert(sum(mask)==1 && results.CommonGatePass(mask), ...
            'Each selected controller/scenario must have one passing result.');
        filename = char(controllers(c)+"_"+scenario_id+".mat");
        trace = load(fullfile(baseline_folder,'traces',filename));
        assert(string(trace.scenario.ScenarioID)==scenario_id, 'Trace scenario mismatch.');
        out = trace.simulation_output;
        [t,x] = read_signal(out.get('x_out'));
        [ti,current] = read_signal(out.get('i_out'));
        [tf,force] = read_signal(out.get('disturbance_force_out'));
        assert(abs(t(end)-cfg.test.stop_time)<1e-8, 'Incomplete position trace.');
        error_mm = 1e3*(x-cfg.test.x_reference);
        post = t>=scenarios.DisturbanceStart_s(s);
        peak = max(abs(error_mm(post)));
        recorded_peak = results.PostDisturbancePeakError_mm(mask);
        assert(abs(peak-recorded_peak)<1e-9, 'Raw peak does not match saved metric.');
        peak_limit = max(peak_limit,max(abs(error_mm(t>=0.8))));
        current_limits(1) = min(current_limits(1),min(current(ti>=0.8)));
        current_limits(2) = max(current_limits(2),max(current(ti>=0.8)));
        traces{s,c} = struct('t',t,'error_mm',error_mm,'ti',ti, ...
            'current',current,'tf',tf,'force',force);
        index = index+1;
        Controller = controllers(c); ScenarioID = scenario_id;
        PeakError_mm = peak; RecoveryTime_s = results.RecoveryTime_s(mask);
        PostCurrentMin_A = min(current(ti>=scenarios.DisturbanceStart_s(s)));
        PostCurrentMax_A = max(current(ti>=scenarios.DisturbanceStart_s(s)));
        measurements{index} = table(Controller,ScenarioID,PeakError_mm, ...
            RecoveryTime_s,PostCurrentMin_A,PostCurrentMax_A);
    end
end

parent = fullfile(baseline_folder,'figures');
if ~isfolder(parent), mkdir(parent); end
run_index = 1;
while isfolder(fullfile(parent,sprintf('review_%03d',run_index)))
    run_index = run_index+1;
end
output = fullfile(parent,sprintf('review_%03d',run_index)); mkdir(output);
details = fullfile(output,'details'); mkdir(details);
peak_limit = max(0.06,1.1*peak_limit);
current_padding = max(0.005,0.1*diff(current_limits));
current_limits = current_limits+[-current_padding,current_padding];
display_floor_mm = 1e-6;
profile_names = ["Pulse","Step","Sine (5 Hz)"];
for s = 1:6
    scenario = scenarios(s,:);
    id = char(scenario.ScenarioID);
    fig = figure('Visible','off','Color','w','Position',[100 100 1150 850]);
    cleanup = onCleanup(@() close(fig));
    layout = tiledlayout(fig,3,1,'TileSpacing','compact','Padding','compact');
    title(layout,sprintf('%s | F = %+.5f N | nominal plant, frozen controllers', ...
        char(profile_names(scenario.DisturbanceMode)),scenario.DisturbanceAmplitude_N), ...
        'Interpreter','none');

    ax = nexttile(layout); hold(ax,'on');
    reference = traces{s,1};
    plot(ax,reference.tf,reference.force,'k','LineWidth',1.4);
    ylabel(ax,'Force (N)'); ylim(ax,[-0.115 0.115]);
    decorate_axis(ax,scenario,cfg,true);

    ax = nexttile(layout); hold(ax,'on');
    for c=1:4
        trace=traces{s,c};
        plot(ax,trace.t,trace.error_mm,'Color',colors(c,:),'LineWidth',1.3);
    end
    yline(ax,0.05,'--','+0.05 mm','Color',[0.5 0.5 0.5], ...
        'LabelHorizontalAlignment','left','HandleVisibility','off');
    yline(ax,-0.05,'--','-0.05 mm','Color',[0.5 0.5 0.5], ...
        'LabelHorizontalAlignment','left','HandleVisibility','off');
    ylabel(ax,'Position error (mm)'); ylim(ax,[-peak_limit peak_limit]);
    legend(ax,cellstr(controllers),'Location','northeast','Orientation','horizontal');
    decorate_axis(ax,scenario,cfg);

    ax = nexttile(layout); hold(ax,'on');
    for c=1:4
        trace=traces{s,c};
        plot(ax,trace.ti,trace.current,'Color',colors(c,:),'LineWidth',1.3);
    end
    ylabel(ax,'Applied current (A)'); ylim(ax,current_limits);
    xlabel(ax,'Time (s)'); decorate_axis(ax,scenario,cfg);
    title(ax,'Disturbance window; initial current transient excluded');
    exportgraphics(layout,fullfile(output,[id '.png']),'Resolution',200);
    print(fig,fullfile(output,[id '.svg']),'-dsvg');
    clear cleanup;

    fig = figure('Visible','off','Color','w','Position',[100 100 1150 420]);
    cleanup = onCleanup(@() close(fig));
    ax = axes('Parent',fig); hold(ax,'on');
    for c=1:4
        trace=traces{s,c};
        plot(ax,trace.t,max(abs(trace.error_mm),display_floor_mm), ...
            'Color',colors(c,:),'LineWidth',1.3);
    end
    ax.YScale='log';
    yline(ax,0.05,'--','0.05 mm band','Color',[0.5 0.5 0.5], ...
        'LabelHorizontalAlignment','left','HandleVisibility','off');
    ylabel(ax,'Absolute position error (mm)'); xlabel(ax,'Time (s)');
    ylim(ax,[display_floor_mm peak_limit]);
    title(ax,{[id ' | absolute error detail'], ...
        'Log scale; values below 1e-6 mm clipped for display only'}, ...
        'Interpreter','none');
    legend(ax,cellstr(controllers),'Location','northeast','Orientation','horizontal');
    decorate_axis(ax,scenario,cfg,true);
    exportgraphics(ax,fullfile(details,[id '_absolute_error.png']),'Resolution',200);
    print(fig,fullfile(details,[id '_absolute_error.svg']),'-dsvg');
    clear cleanup;
end
review = struct('baseline_folder',baseline_folder,'output_folder',output, ...
    'time_window_s',[0.8 cfg.test.stop_time],'display_floor_mm',display_floor_mm, ...
    'peak_axis_limit_mm',peak_limit,'measurements',vertcat(measurements{:}));
writetable(review.measurements,fullfile(output,'plot_checks.csv'));
fid = fopen(fullfile(output,'README.txt'),'w');
assert(fid>=0,'Cannot write plot description.');
cleanup = onCleanup(@() fclose(fid));
fprintf(fid,['Six 10%%-weight force comparisons from retained raw traces.\n', ...
    'Main panels: force, signed position error, applied current.\n', ...
    'Supplementary absolute-error log plots are saved separately under details/.\n', ...
    'All plots use the same colors, scales and time window (0.8 to 5 s).\n', ...
    'Dashed horizontal lines mark the 0.05 mm tracking band.\n', ...
    'Vertical lines mark force onset/removal; the step remains active.\n', ...
    'The log plot clips absolute errors below 1e-6 mm for display only.\n', ...
    'Initial current transient before 0.8 s is excluded.\n', ...
    'Zero recovery time means already within the band, not instantaneous convergence.\n', ...
    'These are deterministic nominal-plant simulations, not sensor-accuracy evidence.\n']);
fprintf('Exported six main comparisons and six separate log details to: %s\n',output);
end

function [time,values] = read_signal(signal)
assert(isa(signal,'timeseries'),'Expected a timeseries signal.');
time=signal.Time(:); values=reshape(signal.Data,[],1);
assert(numel(time)==numel(values) && all(diff(time)>0) && ...
    all(isfinite(time)) && all(isfinite(values)), 'Invalid raw signal.');
end

function decorate_axis(ax,scenario,cfg,show_labels)
if nargin<4, show_labels=false; end
on_label=''; off_label='';
if show_labels, on_label='Force on'; off_label='Force off'; end
grid(ax,'on'); xlim(ax,[0.8 cfg.test.stop_time]);
xline(ax,scenario.DisturbanceStart_s,':',on_label,'Color',[0.5 0.5 0.5], ...
    'HandleVisibility','off');
if scenario.DisturbanceMode~=2
    xline(ax,scenario.DisturbanceEnd_s,':',off_label,'Color',[0.5 0.5 0.5], ...
        'HandleVisibility','off');
end
ax.FontSize=10;
end
