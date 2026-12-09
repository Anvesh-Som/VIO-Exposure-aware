import numpy as np,cv2
W='/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208';C=[]
for n in('mocap-shake','mocap-shake2','running-easy','running-hard'):
    p=f'{W}/data/raw/{n}/left_images/';imu=np.loadtxt(f'{W}/data/raw/{n}/imu_data.txt')[:,:4];imu[:,0]*=1e-6
    t=np.loadtxt(p+'image_timestamps_left.txt')*1e-6;e=np.loadtxt(p+'image_exposures_left.txt')*1e-6;w=np.linalg.norm([np.interp(t,imu[:,0],imu[:,j]) for j in(1,2,3)],axis=0);L=w*e*748
    c=[]
    for j in range(80,len(t)-5):
        i=max(range(j-8,j),key=lambda i:-L[i])
        if L[i]<1.5:c.append((L[j],i,j,L[i]))
    c.sort(reverse=True);u=[]
    for q in c:
        if all(abs(q[2]-v[2])>25 for v in u):u.append(q)
        if len(u)==5:break
    for q in u:
        print(n,q);C.append(np.vstack([cv2.resize(cv2.imread(p+f'{k:05d}.jpg',0),(230,230)) for k in q[1:3]]));cv2.putText(C[-1],f'{n[-6:]} {q[1]} {q[2]} {q[0]:.0f}',(3,14),0,.45,255,1)
while len(C)%10:C.append(C[0]*0)
cv2.imwrite('/tmp/claude-19192/s/136234789142/scratchpad/pair.jpg',np.vstack([np.hstack(C[k:k+10]) for k in range(0,len(C),10)]))
