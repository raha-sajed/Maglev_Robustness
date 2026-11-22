function analysis = analyze_measurement_feedback(run_folder)
%ANALYZE_MEASUREMENT_FEEDBACK Offline audit; never starts a simulation.
% Loads one retained trace at a time. All working arrays are vectors.
% Diagnoses held-position jumps, estimator error and sliding-surface input.
% Interpolated comparisons are diagnostics, not new acceptance criteria.
if nargin < 1
    source = fileparts(mfilename('fullpath'));
    root = fileparts(fileparts(source));
    run_folder = fullfile(root,'Results','Measurement','solver_diagnosis_v1','run_001');
else
    source = fileparts(mfilename('fullpath'));
    root = fileparts(fileparts(source));
end
inputs = load(fullfile(run_folder,'inputs.mat'),'cfg'); cfg = inputs.cfg;
parameters = load(fullfile(root,'Controllers','Adaptive_Fuzzy_SMC','afsmc_final.mat'),'af');
controllers = ["SMC";"AFSMC"];
levels = ["tight_repeat";"step_eighth";"ultra_tight"];
results = table();
for controller = controllers.'
    if controller=="SMC"
        % Constants in the retained smc_robustness controller chart.
        lambda = 50; phi = 1e-4;
    else
        lambda = parameters.af.lambda; phi = parameters.af.phi;
    end
    for level = levels.'
        id = char(lower(controller)+"_"+level);
        trace = load(fullfile(run_folder,[id,'.mat']),'out','settings');
        out = trace.out; settings = trace.settings;
        vhat = out.v_hat_out; t = vhat.Time(:); vh = vhat.Data(:);
        x = out.x_out; v = out.v_out; samples = out.sensor_samples_out;
        st = samples.Time(:); sx = samples.Data(:);
        % All interpolation is one-dimensional, with no pairwise matrices.
        xt = interp1(x.Time(:),x.Data(:),t,'linear');
        vt = interp1(v.Time(:),v.Data(:),t,'linear');
        relative = (t-settings.start_time_s)/settings.sensor_period_s;
        near = round(relative); hit = abs(relative-near)<=1e-9;
        query = t; query(hit) = settings.start_time_s+near(hit)*settings.sensor_period_s;
        query = min(max(query,st(1)),st(end));
        xm = interp1(st,sx,query,'previous');
        logged_surface = out.s_out;
        sm = interp1(logged_surface.Time(:),logged_surface.Data(:),t,'linear');
        reconstructed = vh+lambda*(xm-cfg.test.x_reference);
        assert(all(isfinite([xt;vt;vh;xm;sm])), 'Trace contains invalid diagnostic samples.');
        identity_error = max(abs(sm-reconstructed));
        true_surface = vt+lambda*(xt-cfg.test.x_reference);
        tail_start = cfg.test.start_time+0.9*(cfg.test.stop_time-cfg.test.start_time);
        tail_mask = t>=tail_start;
        tt = t(tail_mask); duration = tt(end)-tt(1);
        assert(duration>0,'Insufficient tail samples.');
        velocity_error = vh-vt; surface_error = sm-true_surface;
        sample_mask = st(2:end)>=tail_start;
        dx = diff(sx); velocity_jumps = dx/settings.estimator_tau_s;
        % q is continuous at a sensor hit; only measured position changes.
        surface_jumps = (1/settings.estimator_tau_s+lambda)*dx;
        entry = table(controller,level,lambda,phi,numel(t), ...
            identity_error,identity_error<=1e-9, ...
            sqrt(trapz(tt,velocity_error(tail_mask).^2)/duration), ...
            sqrt(trapz(tt,surface_error(tail_mask).^2)/duration)/phi, ...
            trapz(tt,double(abs(sm(tail_mask))>phi))/duration, ...
            max(abs(velocity_jumps(sample_mask))), ...
            max(abs(surface_jumps(sample_mask)))/phi, ...
            'VariableNames',{'Controller','SolverSetting','Lambda','Phi_mps', ...
            'LoggedPointCount','SurfaceIdentityMaxError_mps','SurfaceIdentityPass', ...
            'TailVelocityErrorRMS_mps','TailSurfaceMismatchRMS_overPhi', ...
            'TailOutsideBoundaryFraction','TailMaxVelocityJump_mps', ...
            'TailMaxSurfaceJump_overPhi'});
        results = [results;entry]; %#ok<AGROW>
        clear trace out;
    end
end
analysis = struct('results',results,'run_folder',run_folder, ...
    'new_simulations',0,'note', ...
    'Offline feedback diagnostics; no controller redesign conclusion follows automatically.');
parent = fullfile(run_folder,'feedback_audit'); index = 1;
while isfolder(fullfile(parent,sprintf('review_%03d',index))), index=index+1; end
output = fullfile(parent,sprintf('review_%03d',index)); mkdir(output);
writetable(results,fullfile(output,'feedback_diagnostics.csv'));
analysis.output_folder = output;
save(fullfile(output,'analysis.mat'),'analysis');
disp(results); fprintf('Offline audit saved: %s\n',output);
end
