% Sensitivity of the certified disturbance level level* (paper Section 4.3)
% to the constants of the tube that are estimated numerically: the Lipschitz
% constants of the Jacobian (sampled with nL points per step, or scaled by
% Lscale) and the inter-sample bulge d_k (scaled by dscale). Identified
% model, maps 13 and 3, correction budgets cbar = 0 and 0.3 N, as in
% Table 5. The reference is nL = 1000 samples, as in run_certificate.
% Result: results/cert_sensitivity.mat and the printed table.
clearvars
setup;
resultsDir = default_config().resultsDir;

Qx = diag([100 100 10 10 10 10]);
Ru = 1e-3*eye(2);
cases = struct('name',{'nL 1000 (paper)','nL 30','nL 5000','L x2','L x5','d x10','d x100'}, ...
    'Lscale',{1,1,1,2,5,1,1},'nL',{1000,30,5000,1000,1000,1000,1000},'dscale',{1,1,1,1,1,10,100});
cbars = [0 0.3];
maps = [13 3];
res = nan(numel(cases),numel(cbars),numel(maps));
dmax = zeros(1,numel(maps));
for im = 1:numel(maps)
    cfg = default_config(struct('mapNo',maps(im),'model','identified'));
    [map,nodes,path,gp] = build_funnels(cfg);
    cfg.REF = gp.REF;
    model = make_model(cfg);
    nom = get_plan(map,nodes,path,model,cfg);
    K = tvlqr_gains(nom,model,Qx,Ru,Qx);
    for ic = 1:numel(cases)
        cs = cases(ic);
        for jb = 1:numel(cbars)
            certAt = @(lev) certify_plan(nom,tube_zonotope(nom,model,K, ...
                struct('level',lev,'cmax',cbars(jb)*[1;1],'Lscale',cs.Lscale,'nL',cs.nL)), ...
                cfg,0,cs.dscale);
            c0 = certAt(0);
            if ic == 1 && jb == 1
                dmax(im) = max(c0.dint);
            end
            if ~c0.ok
                continue;       % not certified even without disturbance: NaN
            end
            lo = 0; hi = 1;
            for it = 1:12
                mid = (lo+hi)/2;
                if certAt(mid).ok, lo = mid; else, hi = mid; end
            end
            res(ic,jb,im) = lo;
        end
        fprintf('map %2d  %-16s  level*(cbar 0) = %.4f   level*(cbar 0.3) = %.4f\n', ...
            maps(im),cs.name,res(ic,1,im),res(ic,2,im));
    end
    fprintf('map %2d: max inter-sample bulge d_k = %.2e m\n',maps(im),dmax(im));
end
save(fullfile(resultsDir,'cert_sensitivity.mat'),'cases','cbars','maps','res','dmax');
