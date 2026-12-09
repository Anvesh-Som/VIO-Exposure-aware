import sys,numpy as np; sys.path.insert(0,'..')
from loo_gate import read
W='/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'
for s in ('mocap-shake','mocap-shake2'):
    g=np.loadtxt(f'{W}/data/converted/{s}/groundtruth_imu.tum'); I=lambda t:np.array([np.interp(t,g[:,0],g[:,j]) for j in (1,2,3)])
    for a in 'bt':
        z=[]
        for u in read(f'{a}-{s}.gate'):
            c=u['clones'][np.argsort(u['clones'][:,0])]; o,n=c[0],c[-1]
            i=np.searchsorted(g[:,0],[o[0],n[0]])
            if i[0]==0 or i[1]==len(g) or np.diff(g[i[0]-1:i[1]+1,0]).max()>.05: continue
            d=n[6:9]-o[6:9]; D=np.linalg.norm(d); G=np.linalg.norm(I(n[0])-I(o[0]))
            if G<.03: continue
            J=np.zeros(len(u['P'])); J[int(n[1])+3:int(n[1])+6]=d/D; J[int(o[1])+3:int(o[1])+6]=-d/D
            z.append((u['t'],D-G,np.sqrt(J@u['P']@J)))
        z=np.array(z)
        for m,l in ((z[:,0]<1e9,'all'),(z[:,0]<21,'t<21')): e=z[m,1]/z[m,2]; print(s,a,l,len(e),'median |err| mm',1e3*np.median(abs(z[m,1])),'median sigma mm',1e3*np.median(z[m,2]),'median |z|/.674',np.median(abs(e))/.674,'|z|>3',(abs(e)>3).mean())
