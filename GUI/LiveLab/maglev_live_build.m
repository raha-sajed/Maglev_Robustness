function input=maglev_live_build(s,scratch)
% Edit only an unsaved temporary SLX copy. Retain embedded plant/control laws.
root=s.Root;cfg=s.Config;folder=fullfile(root,'Experiments','Robustness');
controller=s.Settings.controller;source=[lower(controller),'_robustness'];model=s.Model;
was_loaded=bdIsLoaded(source);source_cleanup=onCleanup(@()close_source(source,was_loaded));
if was_loaded,assert(strcmp(get_param(source,'Dirty'),'off'),'Source has unsaved edits.');end
scenarios=readtable(fullfile(folder,'parameter_uncertainty_scenarios.csv'),'TextType','string');
scenario=scenarios(string(scenarios.ScenarioID)=="P000_NOMINAL",:);assert(height(scenario)==1);
[original,~]=make_controller_sim_input(controller,scenario,root,folder,cfg);
copyfile(fullfile(folder,[source,'.slx']),fullfile(scratch,[model,'.slx']));
load_system(fullfile(scratch,[model,'.slx']));workspace=get_param(model,'ModelWorkspace');
for n=1:numel(original.Variables)
    v=original.Variables(n);assignin(workspace,v.Name,v.Value);
end
assignin(workspace,'x_reference',s.Settings.reference_m);
assignin(workspace,'sensor_period_s',.001);assignin(workspace,'ekf_settings',s.Observer);
assignin(workspace,'current_initial_A',cfg.nominal.i0);
assignin(workspace,'q_initial_m',cfg.test.x_initial+s.Noise.noise_samples_m(1));
maglev_live_bridge('bind',model,s);
add('simulink/User-Defined Functions/Level-2 MATLAB S-Function','Live IO','FunctionName','maglev_live_bridge');
add('simulink/Discrete/Zero-Order Hold','Position Sensor','SampleTime','.001');
add('simulink/Math Operations/Sum','Measured Position','Inputs','++');
wire('Demux/1','Position Sensor/1');wire('Position Sensor/1','Measured Position/1');wire('Live IO/1','Measured Position/2');
position='Measured Position/1';estimate=position;velocity='Zero/1';current='Saturation/1';
add('simulink/Sources/Constant','Zero','Value','0');
switch controller
    case 'SMC'
        replace('MATLAB Function1/1', 'EKF States/1',false);
        replace('MATLAB Function1/2', 'EKF States/2',false);
        add('simulink/Discrete/Zero-Order Hold','Applied Current Hold','SampleTime','.001');
        add('simulink/Discrete/Unit Delay','Previous Current','SampleTime','.001','InitialCondition','current_initial_A');
        add('simulink/User-Defined Functions/Level-2 MATLAB S-Function','EKF', ...
            'FunctionName','run_smc_ekf_sanity','Parameters','ekf_settings');
        add('simulink/Signal Routing/Demux','EKF States','Outputs','2');
        wire(position,'EKF/1');wire('Previous Current/1','EKF/2');wire('EKF/1','EKF States/1');
        wire('EKF States/1','MATLAB Function1/1');wire('EKF States/2','MATLAB Function1/2');
        wire('Saturation/1','Applied Current Hold/1');current='Applied Current Hold/1';
        replace('MATLAB Function/2',current,true);replace('To Workspace2/1',current,true);
        wire(current,'Previous Current/1');estimate='EKF States/1';velocity='EKF States/2';
        assert_source('MATLAB Function1/1',estimate);assert_source('MATLAB Function1/2',velocity);
        assert_source('EKF/1',position);assert_source('EKF/2','Previous Current/1');
    case 'PID'
        replace('Sum/2',position,true);assert_source('Sum/2',position);
    case 'LQI'
        add('simulink/Math Operations/Sum','Estimator Residual','Inputs','+-');
        add('simulink/Math Operations/Gain','Estimator Rate','Gain','100');
        add('simulink/Continuous/Integrator','Estimator State','InitialCondition','q_initial_m');
        wire(position,'Estimator Residual/1');wire('Estimator State/1','Estimator Residual/2');
        wire('Estimator Residual/1','Estimator Rate/1');wire('Estimator Rate/1','Estimator State/1');
        velocity='Estimator Rate/1';replace('Sum/2',position,true);replace('Sum2/1',position,true);
        replace('Gain_K2/1',velocity,true);
        assert_source('Sum/2',position);assert_source('Sum2/1',position);assert_source('Gain_K2/1',velocity);
end
% F/m is added to acceleration only; original plant uses nominal no-force cfg.
add('simulink/Math Operations/Gain','Force Acceleration','Gain',sprintf('[0;%.17g]',1/cfg.nominal.m),'Multiplication','Matrix(K*u)');
add('simulink/Math Operations/Sum','Forced Derivative','Inputs','++');
replace('Integrator/1','Forced Derivative/1',true);
wire('MATLAB Function/1','Forced Derivative/1');wire('Live IO/2','Force Acceleration/1');
wire('Force Acceleration/1','Forced Derivative/2');
assert_source('Integrator/1','Forced Derivative/1');
assert_source('Force Acceleration/1','Live IO/2');
sources={'Demux/1','Demux/2',position,estimate,velocity,current};
for n=1:6,wire(sources{n},sprintf('Live IO/%d',n));end
% Native continuous guards terminate on crossing the declared envelope.
for n=1:2
    op='<';limit=.006;if n==2,op='>';limit=.010;end
    name=sprintf('Gap%d',n);
    add('simulink/Sources/Constant',name,'Value',num2str(limit,17));
    add('simulink/Logic and Bit Operations/Relational Operator',[name,' Exit'],'Operator',op);
    wire('Demux/1',[name,' Exit/1']);wire([name,'/1'],[name,' Exit/2']);
end
add('simulink/Logic and Bit Operations/Logical Operator','Stop Reasons','Operator','OR','Inputs','3');
add('simulink/Sinks/Stop Simulation','Stop Live');
wire('Gap1 Exit/1','Stop Reasons/1');wire('Gap2 Exit/1','Stop Reasons/2');
wire('Live IO/3','Stop Reasons/3');wire('Stop Reasons/1','Stop Live/1');
log_signal('live_measured',position);log_signal('live_estimated_position',estimate);
log_signal('live_estimated_velocity',velocity);log_signal('live_force','Live IO/2');
log_signal('live_noise','Live IO/1');
logs=find_system(model,'SearchDepth',1,'BlockType','ToWorkspace');
for n=1:numel(logs),set_param(logs{n},'MaxDataPoints','100000','Decimation','1');end
scopes=find_system(model,'SearchDepth',1,'BlockType','Scope');
for n=1:numel(scopes),set_param(scopes{n},'OpenAtSimulationStart','off');end
set_param(model,'SignalInfNanChecking','error');
input=Simulink.SimulationInput(model);
input=input.setModelParameter('SolverType','Variable-step','Solver','ode45', ...
    'StartTime','0','StopTime',num2str(s.Settings.duration_s,17), ...
    'MaxStep',s.Settings.max_step,'RelTol',s.Settings.rel_tol,'AbsTol',s.Settings.abs_tol, ...
    'SimulationMode','normal','ReturnWorkspaceOutputs','on', ...
    'SaveTime','off','SaveState','off','SaveOutput','off','SignalLogging','off');
    function add(library,name,varargin)
        add_block(library,[model,'/',name],varargin{:});
    end
    function wire(src,dst)
        add_line(model,src,dst,'autorouting','on');
    end
    function replace(dst,src,connect)
        [block,port]=split_port(dst);handles=get_param([model,'/',block],'PortHandles');
        line=get_param(handles.Inport(port),'Line');if line~=-1,delete_line(line);end
        if connect,wire(src,dst);end
    end
    function assert_source(dst,src)
        [db,dp]=split_port(dst);[sb,sp]=split_port(src);
        d=get_param([model,'/',db],'PortHandles');p=get_param([model,'/',sb],'PortHandles');
        line=get_param(d.Inport(dp),'Line');assert(line~=-1 && get_param(line,'SrcPortHandle')==p.Outport(sp));
    end
    function log_signal(name,src)
        add('simulink/Sinks/To Workspace',name,'VariableName',name,'SaveFormat','Timeseries', ...
            'SampleTime','.001','MaxDataPoints','10000');wire(src,[name,'/1']);
    end
end
function [name,port]=split_port(value)
k=find(value=='/',1,'last');name=value(1:k-1);port=str2double(value(k+1:end));
end
function close_source(source,was_loaded)
if ~was_loaded && bdIsLoaded(source),close_system(source,0);end
end
