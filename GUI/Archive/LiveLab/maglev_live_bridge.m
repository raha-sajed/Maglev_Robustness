function result=maglev_live_bridge(action,varargin)
% Session registry and sampled Simulink I/O. No plant state enters Outputs.
persistent sessions
if isempty(sessions),sessions=containers.Map('KeyType','char','ValueType','any');end
result=[];
if isa(action,'Simulink.MSFcnRunTimeBlock')
    b=action;b.NumDialogPrms=0;b.NumInputPorts=6;b.NumOutputPorts=3;
    b.SetPreCompInpPortInfoToDynamic;b.SetPreCompOutPortInfoToDynamic;
    for k=1:6
        b.InputPort(k).Dimensions=1;b.InputPort(k).DatatypeID=0;
        b.InputPort(k).Complexity='Real';b.InputPort(k).DirectFeedthrough=false;
        b.InputPort(k).SamplingMode='Sample';
    end
    for k=1:3
        b.OutputPort(k).Dimensions=1;b.OutputPort(k).DatatypeID=0;
        b.OutputPort(k).Complexity='Real';b.OutputPort(k).SamplingMode='Sample';
    end
    b.SampleTimes=[.001 0];b.SimStateCompliance='HasNoSimState';
    b.RegBlockMethod('Outputs',@outputs);b.RegBlockMethod('Update',@update);
    return;
end
switch action
    case 'bind',sessions(varargin{1})=varargin{2};
    case 'get',result=sessions(varargin{1});
    case 'unbind',if isKey(sessions,varargin{1}),remove(sessions,varargin{1});end
end
end
function outputs(b)
s=maglev_live_bridge('get',get_param(bdroot(b.BlockHandle),'Name'));
index=round(b.CurrentTime/.001)+1;
b.OutputPort(1).Data=s.Noise.noise_samples_m(min(index,end));
b.OutputPort(2).Data=s.forceAt(b.CurrentTime);
b.OutputPort(3).Data=double(s.StopRequested);
end
function update(b)
s=maglev_live_bridge('get',get_param(bdroot(b.BlockHandle),'Name'));
values=zeros(1,6);for k=1:6,values(k)=b.InputPort(k).Data;end
s.acceptSample(b.CurrentTime,values);
end
