function review=plot_combined_comparison(run_folder)
%PLOT_COMBINED_COMPARISON Export saved pilot metric comparisons, without simulation.
% review=plot_combined_comparison(folder) validates the original CSV inputs
% through analyze_combined_campaign and exports three PNG/PDF figure pairs.
% No MAT traces are loaded. Original metrics and comparison tables are unchanged.
if nargin<1 || isempty(run_folder)
    root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
    run_folder=fullfile(root,'Results','Combined','ideal_feedback_pilot_v1','run_001');
end
analysis=analyze_combined_campaign(run_folder,false);
run_folder=analysis.run_folder;
controllers=["PID";"LQI";"SMC";"AFSMC"];
scenarios=["C005_COMBINED_M_LOW_K_HIGH_NEG";"C005_COMBINED_M_HIGH_K_LOW_POS"];
labels={ 'Mass -5%, coefficient +5%, negative pulse', ...
    'Mass +5%, coefficient -5%, positive pulse'};
tracking=cell(2,1);effort=cell(2,1);
for s=1:2
    rows=zeros(4,1);
    for c=1:4
        selected=find(analysis.tracking.Controller==controllers(c) & ...
            analysis.tracking.ScenarioID==scenarios(s));
        assert(isscalar(selected),'Expected one matched comparison per controller.');
        rows(c)=selected;
    end
    tracking{s}=analysis.tracking(rows,:);
    [found,indices]=ismember(tracking{s}.CaseID,analysis.effort.CaseID);
    assert(all(found),'Matched effort rows are missing.');
    effort{s}=analysis.effort(indices,:);
end
parent=fullfile(run_folder,'figures');
if ~isfolder(parent),mkdir(parent);end
index=1;
while isfolder(fullfile(parent,sprintf('review_%03d',index)))
    index=index+1;
end
output=fullfile(parent,sprintf('review_%03d',index));mkdir(output);
files=strings(0,1);
% Shared limits allow direct comparison between the two scenario panels.
rmse_limit=1.2*max(analysis.tracking{:, ...
    {'NominalRMSE_mm','ParameterRMSE_mm','ForceRMSE_mm','CombinedRMSE_mm'}},[],'all');
peak_limit=1.2*max(analysis.tracking{:,{'ForcePostPeak_mm','CombinedPostPeak_mm'}},[],'all');
recovery_limit=max(.05,1.2*max(analysis.tracking{:, ...
    {'ForceRecovery_s','CombinedRecovery_s'}},[],'all'));

fig=new_figure([1200 800]);cleanup=onCleanup(@() close(fig));
layout=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
title(layout,{'Combined pilot | ideal-state feedback | frozen controllers', ...
    'Whole-run RMS and post-start peak measure different parts of the response'});
for s=1:2
    row=tracking{s};ax=nexttile(layout,s);
    bars(ax,row{:,{'NominalRMSE_mm','ParameterRMSE_mm','ForceRMSE_mm','CombinedRMSE_mm'}},controllers);
    ylim(ax,[0 rmse_limit]);ylabel(ax,'Tracking RMS (mm), 0-5 s');
    title(ax,labels{s});legend(ax,{'Nominal','Parameter only','Force only','Combined'}, ...
        'Location','northoutside','Orientation','horizontal');
    ax=nexttile(layout,s+2);
    bars(ax,row{:,{'ForcePostPeak_mm','CombinedPostPeak_mm'}},controllers);
    ylim(ax,[0 peak_limit]);ylabel(ax,'Peak absolute error (mm), 1-5 s');
    title(ax,'Matched force-only versus combined cases');
    legend(ax,{'Force only','Combined'},'Location','northoutside','Orientation','horizontal');
end
files=[files;export_pair(layout,output,'tracking_metrics')];
clear cleanup;

fig=new_figure([1200 480]);cleanup=onCleanup(@() close(fig));
layout=tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');
title(layout,{'Recovery after pulse end at 1.2 s | error band +/-0.05 mm, hold 0.2 s', ...
    'Zero means the recovery condition is already met at pulse end; it does not mean zero error'});
for s=1:2
    ax=nexttile(layout);bars(ax,tracking{s}{:,{'ForceRecovery_s','CombinedRecovery_s'}},controllers);
    ylim(ax,[0 recovery_limit]);ylabel(ax,'Recovery delay after pulse end (s)');
    title(ax,labels{s});legend(ax,{'Force only','Combined'}, ...
        'Location','northoutside','Orientation','horizontal');
end
files=[files;export_pair(layout,output,'recovery_metrics')];
clear cleanup;

fig=new_figure([1300 500]);cleanup=onCleanup(@() close(fig));
layout=tiledlayout(fig,1,3,'TileSpacing','compact','Padding','compact');
title(layout,{'Combined-case current metrics | whole run, 0-5 s', ...
    'Includes initial transient; current-deviation integral is not electrical energy'});
fields={'CombinedMaxCurrent_A','CombinedSaturation_s','CombinedCurrentDeviationIntegral_A2s'};
ylabels={'Maximum applied current (A)','Saturation duration (ms)', ...
    'Integral of (i-i_{nominal})^2 dt (A^2 s)'};
for k=1:3
    values=[effort{1}.(fields{k}),effort{2}.(fields{k})];
    if k==2,values=1000*values;end
    ax=nexttile(layout);bars(ax,values,controllers);ylabel(ax,ylabels{k});
    ylim(ax,[0 max(1e-12,1.2*max(values,[],'all'))]);
    if k==1
        ylim(ax,[0 1.2]);
        yline(ax,1,'--','Applied current limit','HandleVisibility','off');
    end
    legend(ax,{'Low mass / high coefficient / negative pulse', ...
        'High mass / low coefficient / positive pulse'},'Location','southoutside');
end
files=[files;export_pair(layout,output,'current_metrics')];
clear cleanup;
review=struct('schema','combined-plot-review-v1','output_folder',output, ...
    'files',files,'comparison_count',8,'simulations_run',0,'trace_loads',0, ...
    'analysis_provenance',analysis.provenance);
fprintf('Exported three PNG/PDF figure pairs. No simulations or trace loads.\nSaved: %s\n',output);
end

function fig=new_figure(size_px)
fig=figure('Visible','off','Color','w','Position',[100 100 size_px]);
end

function bars(ax,values,controllers)
assert(all(isfinite(values(:))) && all(values(:)>=0),'Plot metrics must be finite and nonnegative.');
handles=bar(ax,values,'grouped');
colors=[.65 .65 .65;.20 .60 .25;.85 .325 .098;.494 .184 .556];
if size(values,2)==2,colors=colors([1 4],:);end
for k=1:numel(handles)
    handles(k).FaceColor=colors(k,:);
    text(ax,handles(k).XEndPoints,handles(k).YEndPoints, ...
        compose('%.3g',values(:,k)), 'HorizontalAlignment','center', ...
        'VerticalAlignment','bottom','FontSize',8);
end
set(ax,'XTick',1:4,'XTickLabel',cellstr(controllers),'FontSize',10);
grid(ax,'on');ax.YGrid='on';ax.XGrid='off';ax.Box='off';
end

function files=export_pair(layout,folder,name)
png=fullfile(folder,[name,'.png']);pdf=fullfile(folder,[name,'.pdf']);
exportgraphics(layout,png,'Resolution',180);
exportgraphics(layout,pdf,'ContentType','vector');
assert(isfile(png) && isfile(pdf),'Figure export failed.');
files=[string(png);string(pdf)];
end
