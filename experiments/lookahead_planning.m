% Look-ahead of the trajectory optimization (paper Section 4.1, "Look-ahead"):
% plan Map 1 (map 3) with the TO looking one region ahead (cfg.toLookahead = 1)
% and two regions ahead (the method of the paper), for both models, with a
% large failure budget (cfg.maxPlanFails = 40) and at most 6 retries per
% region (speed down to 0.75^6 = 0.18). Prints every region that needed a
% retry, with the speed scales, exitflags and constraint violations of its
% attempts, and the region where planning stops.
% Result: results/lookahead_planning.mat (plan statistics and plans).
clearvars
setup;
resultsDir = default_config().resultsDir;
models = {'fossen','identified'};
P = struct;
for im = 1:numel(models)
    for look = [1 2]
        cfg = default_config(struct('mapNo',3,'model',models{im},'toLookahead',look, ...
            'maxPlanFails',40,'maxSegRetries',6));
        [map,nodes,path,gp] = build_funnels(cfg);
        cfg.REF = gp.REF;
        model = make_model(cfg);
        [nom,st] = plan_trajectory(map,nodes,path,model,cfg);
        key = sprintf('%s_look%d',models{im},look);
        P.(key).stats = st;
        P.(key).nom = nom;
        fprintf('\n%s: ok = %d, %d failed attempts, total %.1f s\n',key,st.ok,st.fails,st.totalTime);
        a = st.attempt;     % [region exitflag iterations violation speedScale]
        bad = a(:,2) <= 0 & ~(a(:,2) == 0 & a(:,4) <= cfg.toConTol);
        for r = unique(a(bad,1)).'
            rr = a(a(:,1) == r,:);
            fprintf('  region %2d: attempts at speed scale %s, exitflags %s, violation %s\n', r, ...
                mat2str(rr(:,5).',3), mat2str(rr(:,2).'), mat2str(rr(:,4).',2));
        end
        if ~st.ok
            fprintf('  stopped at region %d\n',st.failSeg);
        end
    end
end
save(fullfile(resultsDir,'lookahead_planning.mat'),'P');
