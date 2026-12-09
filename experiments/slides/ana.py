# median smear at 20 ms per sequence; one frame with that median smear for desk and shake
import numpy as np, subprocess
R='/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/data/raw/'
for s in '3d-trans 6dof desk desk2 shake'.split():
    imu=np.loadtxt(R+f'mocap-{s}/imu_data.txt');t=imu[:,0]/1e6;w=np.linalg.norm(imu[:,1:4],axis=1)
    T=np.loadtxt(R+f'mocap-{s}/left_images/image_timestamps_left.txt')/1e6
    g=np.loadtxt(R+f'../converted/mocap-{s}/groundtruth_imu.tum')[:,0]
    L=np.array([np.interp(np.linspace(x-.01,x+.01,9),t,w).mean()*.02*748 for x in T]);i=np.arange(len(T));ok=(i>=62)
    m=np.median(L[ok]);c=i[ok][np.argsort(abs(L[ok]-m))[:6]];print(s,len(T),'median smear px at 20 ms',round(m,1),'p90',round(np.percentile(L[ok],90),1),c)
    if s in('desk','shake'):
        for k in c[:6]: subprocess.run(['cp',R+f'{s}-b20/left_images/{k:05d}.jpg',f'/tmp/claude-19192/s/136234789142/scratchpad/{s}_{k}.jpg'],check=True)
