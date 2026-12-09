import sys,numpy as np; sys.path.insert(0,'/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/research'); sys.dont_write_bytecode=True
from loo_gate import *
from multiprocessing import Pool
F=15
def one(a):
    name,K=a; U=read(f'{W}/runs/lowblur/{name}.gate'); t0=U[0]['t']+1; R=[]; g=np.random.default_rng(1)
    for u in U:
        if not(t0<u['t']<22) or len(u['tracks'])<8: continue
        ix=np.concatenate([np.arange(6)+int(c) for c in u['clones'][:,1]]); pos={j:k for k,j in enumerate(ix)}; P=u['P'][np.ix_(ix,ix)]; H=[]
        for q in u['tracks']: h=np.zeros((len(q['r']),len(ix))); h[:,[pos[j] for j in q['ids']]]=q['H']; H.append(h)
        r=[q['r'] for q in u['tracks']]
        # null simulation: consistent filter, all tracks fine, true pose error ~ P (rs) ; and overconfident: pose error ~ 25 P (rb)
        Lc=np.linalg.cholesky(P+1e-14*np.eye(len(P))); e=Lc@g.normal(size=len(P)); ns=[g.normal(size=len(q)) for q in r]; rs=[h@e+n for h,n in zip(H,ns)]; rb=[F*h@e+n for h,n in zip(H,ns)]
        for k,q in enumerate(u['tracks']):
            o=[j for j in range(len(H)) if j!=k]; n=len(r[k]); x,C=robust(K*P,[H[j] for j in o],[r[j] for j in o])
            xs,Cs=robust(K*P,[H[j] for j in o],[rs[j] for j in o]); xb,Cb=robust(K*P,[H[j] for j in o],[rb[j] for j in o])
            z=-r[k]
            # track-specific smooth error: part of r in range(H sqrt P) direction, random sign/direction within the pose-explainable space, same length
            s=H[k]@(Lc@g.normal(size=len(P))); s*=np.linalg.norm(r[k])/np.linalg.norm(s)
            S=H[k]@C@H[k].T
            R.append((q['chi2']>q['th'],test(H[k],r[k]-H[k]@x,C)<=q['th'],test(H[k],z-H[k]@x,C)<=q['th'],test(H[k],s-H[k]@x,C)<=q['th'],test(H[k],r[k],C)<=q['th'],np.median(np.linalg.eigvalsh(S)),np.linalg.eigvalsh(S)[-1],
              test(H[k],rs[k]-H[k]@xs,Cs)<=q['th'],test(H[k],rb[k],P)>q['th'],test(H[k],rb[k]-H[k]@xb,Cb)<=q['th'],(test(H[k],r[k],K*P)<=q['th'])))
    R=np.array(R,float); j=R[:,0]>0; b=R[:,8]>0
    return f'{name} K={K:g} n={len(R)} rej={j.mean():.2f} | rejected: pass {R[j,1].mean():.2f}, sign-flipped r {R[j,2].mean():.2f}, random pose-shaped dir {R[j,3].mean():.2f}, no pose correction x=0 but C {R[j,4].mean():.2f}, prior inflation alone (K*P, no other tracks) {R[j,10].mean():.2f}; max eig HCH med {np.median(R[j,6]):.1f} | sim consistent pass {R[:,7].mean():.3f}; sim pose err 15x: rejected {b.mean():.2f}, rescued {R[b,9].mean():.2f}'
if __name__=='__main__':
    with Pool(8) as p:
        for l in p.imap(one,[(s,K) for s in('mocap-shake2','mocap-shake','mocap-6dof','mocap-desk') for K in(100,1e4)]): print(l,flush=True)
