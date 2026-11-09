function report=maglev_live_unit_check(root)
% Pure lifecycle/scheduling tests. Synthetic observations, NO plant simulation.
if nargin<1,root=fileparts(fileparts(fileparts(mfilename('fullpath'))));end
addpath(fullfile(root,'Experiments','Robustness'));
rng_before=rng;
a=MaglevLiveSession(root,struct('noise_std_m',5e-6,'pace',false));
b=MaglevLiveSession(root,struct('noise_std_m',5e-6,'pace',false));
assert(isequaln(a.Noise,b.Noise) && isequaln(rng_before,rng));
z=MaglevLiveSession(root,struct('pace',false));assert(all(z.Noise.noise_samples_m==0));
assert(~a.requestPulse());a.Status='running';a.InvocationClock=tic;
a.acceptSample(0,[.009 0 .009 .009 0 .32]);
a.acceptSample(.5,[.008 0 .008 .008 0 .32]);
assert(a.requestPulse());assert(~a.requestPulse());
assert(a.Events(1,2)==.501 && abs(a.Events(1,3)-.701)<1e-12);
force=arrayfun(@(t)a.forceAt(t),(0:2000)'*.001);
assert(nnz(force)==200 && abs(sum(force)*.001-.01962*.2)<1e-12);
assert(a.forceAt(.5)==0 && abs(a.forceAt(.501)-.01962)<1e-15 && a.forceAt(.701)==0);
a.togglePause();assert(a.Paused && strcmp(a.Status,'paused') && ~a.requestPulse());
assert(a.Data(end,1)==.5);a.togglePause();assert(strcmp(a.Status,'running'));
a.requestStop();assert(a.StopRequested && ~a.requestPulse() && strcmp(a.Reason,'user_stop'));
b.Status='running';b.ResetRequested=true;b.requestStop('reset');
assert(b.ResetRequested && b.StopRequested && strcmp(b.Reason,'reset'));
assert(isempty(z.Data) && isempty(z.Events) && ~z.StopRequested && ~z.Paused);
report=struct('pass',true,'plant_simulations',0,'ui_tests',0, ...
    'checks',{{'Private deterministic noise stream','Zero-noise identity', ...
    'Causal next-hit force scheduling','No overlapping pulse','Exact half-open pulse duration', ...
    'Pause freezes command time / rejects force','Stop rejects force','Reset stop identity', ...
    'Fresh session has no prior state'}});
disp(report);
end
