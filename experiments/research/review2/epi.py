import sys,json,numpy as np,cv2
W='/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'; sys.path.insert(0,W+'/repo/project_tools/tumvie_galactic'); sys.dont_write_bytecode=True
from convert_tumvie import pose_matrix
def cal(c):
    v=json.load(open(f'{W}/repo/project_tools/tumvie_galactic/calibration/camera-calibration{c}.json'))['value0']; o=[]
    for i in (0,1):
        q=v['intrinsics'][i]['intrinsics']; o.append((np.array([[q['fx'],0,q['cx']],[0,q['fy'],q['cy']],[0,0,1.]]),np.array([q[k] for k in('k1','k2','k3','k4')]),pose_matrix(v['T_imu_cam'][i])))
    return o
def test(s,k,c,shift=0):
    a=cv2.imread(f'{W}/data/raw/{s}/left_images/{k:05d}.jpg',0); b=cv2.imread(f'{W}/data/raw/{s}/right_images/{k+shift:05d}.jpg',0)
    f=cv2.ORB_create(3000); p,d=f.detectAndCompute(a,None); q,e=f.detectAndCompute(b,None)
    if d is None or e is None: return None
    m=[x for x in cv2.BFMatcher(cv2.NORM_HAMMING,True).match(d,e) if x.distance<40]
    if len(m)<15: return len(m)
    P=np.array([p[x.queryIdx].pt for x in m]);Q=np.array([q[x.trainIdx].pt for x in m]); C=cal(c); T=np.linalg.inv(C[1][2])@C[0][2]; t=T[:3,3]
    E=np.array([[0,-t[2],t[1]],[t[2],0,-t[0]],[-t[1],t[0],0]])@T[:3,:3]
    x,y=[np.c_[cv2.fisheye.undistortPoints(z.reshape(-1,1,2),c_[0],c_[1]).reshape(-1,2),np.ones(len(z))] for z,c_ in((P,C[0]),(Q,C[1]))]
    l=x@E.T; n=y@E; r=745*(y*l).sum(1)/np.sqrt(l[:,0]**2+l[:,1]**2+n[:,0]**2+n[:,1]**2)
    g=abs(r)<5; return f'n={len(m)} in5px={g.mean():.2f} median signed {np.median(r[g]):+.2f} median abs {np.median(abs(r[g])):.2f}'
for s,c in (('mocap-6dof','B'),('mocap-shake','B'),('mocap-desk','A'),('skate-easy','A'),('skate-hard','B'),('running-easy','B')):
    for k in (30,100,200,300): print(s,k,'set used',c,test(s,k,c),'| other set',test(s,k,'AB'.replace(c,'')))
for k,sh in ((25,0),(26,0),(26,1),(26,-1),(27,0)): print('skate-hard',k,sh,test('skate-hard',k,'B',sh))
for k,sh in ((35,0),(36,0),(36,1),(37,0)): print('skate-easy',k,sh,test('skate-easy',k,'A',sh))
# all yaml configs against json, conversion
