function scenarios = build_disturbance_scenarios(cfg)
%BUILD_DISTURBANCE_SCENARIOS Frozen force profiles on the nominal plant.
% Three profiles, three amplitudes, and two force directions: 18 cases.
rows = cell(18,1);
n = 0;
profiles = ["pulse", "step", "sine"];
for mode = 1:3
    for level = 1:3
        for direction = [-1, 1]
            n = n+1;
            ScenarioNumber = n;
            ScenarioID = "D_"+upper(profiles(mode))+"_"+ ...
                compose("%02d",100*cfg.disturbance.weight_fractions(level))+ ...
                "_"+string(direction);
            Stage = "disturbance";
            Severity = cfg.uncertainty.names(level);
            Description = profiles(mode)+" force on nominal plant";
            MassScale = 1; KScale = 1;
            MassActual_kg = cfg.nominal.m; KActual = cfg.nominal.k;
            GravityActual_m_s2 = cfg.nominal.g;
            DisturbanceMode = mode;
            DisturbanceAmplitude_N = direction* ...
                cfg.disturbance.weight_fractions(level)*cfg.nominal.m*cfg.nominal.g;
            DisturbanceStart_s = 1;
            DisturbanceEnd_s = 1.2;
            if mode == 2, DisturbanceEnd_s = cfg.test.stop_time; end
            if mode == 3, DisturbanceEnd_s = 3; end
            DisturbanceFrequency_Hz = 0;
            if mode == 3, DisturbanceFrequency_Hz = 5; end
            PositionNoiseStd_m = 0; RandomSeed = 0;
            rows{n} = table(ScenarioNumber, ScenarioID, Stage, Severity, ...
                Description, MassScale, KScale, MassActual_kg, KActual, ...
                GravityActual_m_s2, DisturbanceMode, DisturbanceAmplitude_N, ...
                DisturbanceStart_s, DisturbanceEnd_s, DisturbanceFrequency_Hz, ...
                PositionNoiseStd_m, RandomSeed);
        end
    end
end
scenarios = vertcat(rows{:});
end
