import sys,re,numpy as np; sys.path.insert(0,'..')
from loo_gate import read
from scipy.stats import chi2
def em(u,nu=4,its=10):
    N=len(u['P']); H=np.zeros((sum(len(q['r']) for q in u['tracks']),N)); r=[];tr=[];i=0
    for q in u['tracks']:
        n=len(q['r']); H[i:i+n][:,q['ids']]=q['H']; r.append(q['r']); tr.append(slice(i,i+n)); i+=n
    r=np.concatenate(r); P=u['P']; w=np.ones(i); hist=[]
    for k in range(its):  # covariance form, independent of the C++ information form
        S=H@P@H.T+np.diag(1/w); K=np.linalg.solve(S,H@P).T; x=K@r; C=P-K@H@P; e=r-H@x; V=np.einsum('ij,jk,ik->i',H,C,H); w=w.copy(); dw=0
        for t in tr:
            n=t.stop-t.start; nw=(nu+n)/(nu+e[t]@e[t]+V[t].sum()); dw=max(dw,abs(np.log(nw/w[t.start]))); w[t]=nw
    S=H@P@H.T+np.diag(1/w); K=np.linalg.solve(S,H@P).T
    return w,tr,K@r,P-K@H@P,dw,r,H
for s in ('mocap-shake','mocap-shake2'):
    U=read(f't-{s}.gate'); B=read(f'b-{s}.gate'); L=re.findall(r'BLAME\]: (\S+) tracks (\d+) lambda (\S+) mean weight (\S+)',open(f't-{s}.log').read()); lg={a:(int(b),float(d)) for a,b,c,d in L}
    print(s,'updates',len(U),'logged',len(L),'lambda',set(c for _,_,c,_ in L)); bad=0;dm=[];dP=[];dW=[];W=[];conv=[];rows=[];xs=[];dq=[]
    for k,u in enumerate(U):
        if not u['tracks']: continue
        w,tr,x,C,dw,r,H=em(u); w2,_,x2,C2,_,_,_=em(u,its=300); conv.append((dw,np.linalg.norm((x2-x)[:15]/np.sqrt(np.diag(C)[:15]+1e-18))/15**.5))
        n,m=lg['%.6f'%u['t']]; assert n==len(u['tracks']); dm.append(abs(w.mean()-m))
        for q,t in zip(u['tracks'],tr): rows.append((u['t'],len(q['r']),q['chi2'],q['th'],w[t.start],q['r']@q['r'],np.isfinite(q['r']).all() and np.isfinite(q['H']).all(),np.linalg.norm(q['H']),np.linalg.norm(q['p'])))
        # clones that survive to the next dump: covariance and position must equal the posterior
        if k+1<len(U):
            v=U[k+1]; a={c[0]:c for c in u['clones']}; b={c[0]:c for c in v['clones']}; com=[t for t in a if t in b]
            ia=np.concatenate([np.arange(6)+int(a[t][1]) for t in com]); ib=np.concatenate([np.arange(6)+int(b[t][1]) for t in com])
            Ca=C[np.ix_(ia,ia)];Cb=v['P'][np.ix_(ib,ib)]; dP.append(np.abs(Ca-Cb).max()/np.abs(Cb).max())
            dx=np.array([a[t][6:9]+x[int(a[t][1])+3:int(a[t][1])+6]-b[t][6:9] for t in com]); dq.append(np.abs(dx).max())
    R=np.array(rows,float); conv=np.array(conv); g=R[:,2]>R[:,3]
    print(' max |mean w - log|',max(dm),' post cov rel err',np.median(dP),max(dP),' clone pos err m',np.median(dq),max(dq))
    print(' 10 vs 300 its: last log-step median/max',np.median(conv[:,0]),conv[:,0].max(),' state diff in sigma median/95/max',np.percentile(conv[:,1],[50,95,100]))
    print(' tracks',len(R),'nonfinite',int((R[:,6]==0).sum()),'gate would reject',g.mean(),' w percentiles rejected',np.percentile(R[g,4],[0,5,50,95,100]).round(3),'accepted',np.percentile(R[~g,4],[0,5,50,95,100]).round(3))
    print(' w>1 frac all/rej',(R[:,4]>1).mean(),(R[g,4]>1).mean(),'max chi2/dof',(R[:,2]/R[:,1]).max(),'max |r| whitened',np.sqrt(R[:,5]).max(),'|H| max',R[:,7].max())
    for lo,hi in ((1,1),(3,7),(9,19)):
        m=(R[:,1]>=lo)&(R[:,1]<=hi); print('  dof',lo,hi,'n',m.sum(),'median w',np.median(R[m,4]) if m.any() else 0)
    Rb=np.array([(q['chi2'],q['th'],np.isfinite(q['r']).all()) for u in B for q in u['tracks']]); print(' baseline run tracks',len(Rb),'rejected',(Rb[:,0]>Rb[:,1]).mean(),'updates',len(B))
    sb={(u['t'],q['id']) for u in B for q in u['tracks']}; st={(u['t'],q['id']) for u in U for q in u['tracks']}; print(' track sets common/only base/only t',len(sb&st),len(sb-st),len(st-sb))
    for a in 'btgu':
        z=np.loadtxt(f'{a}-{s}.txt'); z0=np.loadtxt(f'b-{s}.txt'); print(' ',a,len(z),'first pose equal',np.array_equal(z[0],z0[0]),'first differing row',next((i for i in range(min(len(z),len(z0))) if not np.array_equal(z[i],z0[i])),None),'t0',z[0,0],'first update',U[0]['t'],'P0 equal',np.array_equal(U[0]['P'],B[0]['P']))
