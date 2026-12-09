import numpy as np
W='/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'
F={'base':'abc_q/v14-baseline@imutumvi','soft':'abc_q/v14-baseline~4,0+0.6,0@imutumvi','ours':'abc_e/v14-baseline~4,0+0.6,0.065@imutumvi'}
for s in('mocap-1d-trans','mocap-3d-trans','mocap-6dof','mocap-desk','mocap-desk2','mocap-shake','mocap-shake2','running-easy','running-hard','skate-easy','skate-hard','slide'):
    g=np.loadtxt(f'{W}/data/converted/{s}/groundtruth_imu.tum');E=[]
    for k in range(22,44,3):
        R=[np.loadtxt(f'{W}/runs/{f}-{s}-{k}.txt') for f in F.values()];t=R[0][:,0]
        for r in R[1:]:t=np.intersect1d(t,r[:,0])
        t=t[(t>g[0,0]+.01)&(t<g[-1,0]-.01)];i=np.searchsorted(g[:,0],t);t=t[g[i,0]-g[i-1,0]<=.05];y=np.column_stack([np.interp(t,g[:,0],g[:,j]) for j in(1,2,3)]);y-=y.mean(0);e=[]
        for r in R:
            x=r[np.isin(r[:,0],t),5:8];x=x-x.mean(0);A,_,B=np.linalg.svd(x.T@y);e.append(100*np.sqrt(((x@A@np.diag([1,1,np.linalg.det(A@B)])@B-y)**2).sum(1).mean()))
        E.append(e)
    E=np.array(E);print(s,'mean',E.mean(0).round(3),'median',np.median(E,0).round(3),'ours<base',(E[:,2]<E[:,0]).sum(),'ours<soft',(E[:,2]<E[:,1]).sum(),'len s',round(R[0][-1,0]-R[0][0,0]))
    if s in('running-easy','slide','mocap-shake2'):print(E.round(1).tolist())
