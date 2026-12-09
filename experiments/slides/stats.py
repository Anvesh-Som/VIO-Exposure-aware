import numpy as np,pandas as pd
for s in('running-easy','mocap-shake','mocap-shake2'):
    o=pd.read_csv(f'rec/{s}-base/observations.csv',low_memory=False);u=pd.read_csv(f'rec/{s}-base/msckf_observations.csv')
    for d in(o,u):d['q']=(d.time*1e4).round().astype(int)
    print(s,'exposure ms',(o.exposure_s*1e3).quantile([.05,.5,.95]).round(2).tolist(),'smear px',o.blur_px.quantile([.1,.5,.9,.99]).round(2).tolist())
    u=u.merge(o[['q','feature_id','blur_px']],on=['q','feature_id'],how='left')
    if s=='mocap-shake2':u=u[u.time<22]
    g=u.groupby(['feature_id','track_chi2']).agg(p=('track_gate_passed','first'),L=('blur_px','mean'),t=('time','max')).reset_index();g=g[g.L.notna()]
    print(' reject all',round(1-g.p.mean(),3),{str(k):(round(1-x.p.mean(),3),len(x)) for k,x in g.groupby(pd.cut(g.L,[0,2,6,13,99]))})
