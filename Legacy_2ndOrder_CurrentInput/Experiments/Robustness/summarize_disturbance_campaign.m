function summary = summarize_disturbance_campaign(results)
%SUMMARIZE_DISTURBANCE_CAMPAIGN Group outcomes by controller and force profile.
controllers=unique(results.Controller,'stable');
rows=struct([]); n=0;
profiles=["pulse","step","sine"];
for c=1:numel(controllers)
    for mode=1:3
        subset=results(results.Controller==controllers(c) & ...
            results.DisturbanceMode==mode,:);
        n=n+1;
        rows(n).Controller=controllers(c);
        rows(n).Profile=profiles(mode);
        rows(n).Cases=height(subset);
        rows(n).SimulationPasses=sum(subset.SimulationPass);
        rows(n).GatePasses=sum(subset.CommonGatePass);
        rows(n).GatePassRate_pct=100*sum(subset.CommonGatePass)/height(subset);
        rows(n).WorstPeakError_mm=max(subset.PostDisturbancePeakError_mm,[],'omitnan');
        rows(n).WorstRMSE_mm=max(subset.PostDisturbanceRMSE_mm,[],'omitnan');
        rows(n).WorstTailMaxError_mm=max(subset.TailMaxError_mm,[],'omitnan');
        rows(n).RecoveryPasses=sum(subset.RecoveryPass);
        rows(n).WorstObservedRecovery_s=max(subset.RecoveryTime_s,[],'omitnan');
        rows(n).WorstSaturationDuration_s=max(subset.SaturationDuration_s,[],'omitnan');
    end
end
summary=struct2table(rows);
end
