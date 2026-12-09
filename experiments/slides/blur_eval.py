import sys,numpy as np;sys.path.insert(0,'/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/research')
from blur import score
I='@imutumvi-'
for s in('3d-trans','6dof','desk','desk2','shake'):
    print(s)
    for e in('native',10,20,30,40):
        F=[f'abc_q/v14-baseline{I}mocap-{s}',f'abc_q/v14-baseline~4,0+0.6,0{I}mocap-{s}',f'abc_e/v14-baseline~4,0+0.6,0.065{I}mocap-{s}',f'abc_e/v14-isotropic{I}mocap-{s}'] if e=='native' else [f'blur/v14-baseline{I}{s}-b{e}',f'blur/v14-baseline~4,0+0.6,0{I}{s}-b{e}',f'slides_exp/v14-baseline~4,0+0.6,0.065{I}{s}-b{e}',f'blur/v14-isotropic{I}{s}-b{e}']
        E,n=score('mocap-'+s,F);print(f'  {e}: base/soft/ours/iso median',np.median(E,0).round(3),'mean',E.mean(0).round(3),'ours<base',(E[:,2]<E[:,0]).sum(),'ours<soft',(E[:,2]<E[:,1]).sum(),'>1m',(E>100).sum(0),flush=True)
