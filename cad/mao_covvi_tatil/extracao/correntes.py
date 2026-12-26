"""Laços livres como correntes de N trechos em arco; corrige a troca de lado do cálculo e ajusta a_i + r_i*s. saida: correntes.pkl"""
import pickle,numpy as np;from ger import ENT,SAI
from scipy.optimize import least_squares
N=12;L=pickle.load(open(ENT/'lacos.pkl','rb'));O=[]
nm=lambda v:np.linalg.norm(v,axis=-1)
for l in L:
    C=np.array(l['C']);U,P,t,b=(np.array(l[k]) for k in('U','P','t','b'));X=np.stack([(C-P)@t,(C-P)@b],-1);dl=(C[:,-1]-P)@U
    # lado continuo: reflete na corda as poses em que o calculo original troca de lado
    s0=None;v0=None;vir=0
    for q in range(21):
        v=X[q,-1]-X[q,0];v=v/nm(v)
        if v0 is not None and v@v0<0 and nm(X[q,-1]-X[q,0])<4:v=-v
        k=np.array([-v[1],v[0]]);h=np.mean((X[q]-X[q,0])@k);s=np.sign(h);v0=v
        if s0 is not None and s!=s0:X[q]=X[q]-2*np.outer((X[q]-X[q,0])@k,k);vir+=1
        s0=s0 or s
    ix=np.linspace(0,160,N+1).round().astype(int);A=X[:,ix];D=np.diff(A,axis=1);S=np.linspace(0,1,21);ln=nm(D).mean(0);th=np.unwrap(np.unwrap(np.arctan2(D[...,1],D[...,0]),axis=1),axis=0)
    def cad(x,S=S):T=x[:N]+np.outer(S,x[N:]);return np.concatenate([np.zeros((len(S),1,2)),np.cumsum(np.stack([ln*np.cos(T),ln*np.sin(T)],-1),1)],1)
    pf=np.where(S<=.85,1,.45)[:,None,None];w=np.full(N+1,.25);w[-1]=14;w[1]=1;w[-2]=2
    f=lambda x:np.r_[((cad(x)-A)*w[None,:,None]*pf).ravel(),1.2*np.diff(x[N:],2),4*(x[:N]-th[0]),2.*np.diff(x[:N]+.8*x[N:],2)];z=least_squares(f,np.r_[th[0],(th[16]-th[0])/.8]);e=nm(cad(z.x)-A)
    m=X[:,(ix[:-1]+ix[1:])//2]-A[:,:-1];d=D/nm(D)[...,None];fl=(m[...,1]*d[...,0]-m[...,0]*d[...,1])[:17].mean(0)
    O.append(dict(n=l['n'],k=l['k'],l=l['l'],ch=l['ch'],d=l['d'],W=l['W'],P=P,t=t,b=b,U=U,ln=ln,a=z.x[:N],r=z.x[N:],fl=fl,dl=float(dl[:15].mean())/N,fim=e[:,-1],X=cad(z.x),A=A))
    print(l['n'],l['k'],l['l'],'->',l['ch'],'viradas',vir,'fim max ate 85%% %.2f, 100%% %.2f'%(e[:18,-1].max(),e[:,-1].max()),'forma %.1f'%e.max(),'dl %.2f..%.2f'%(dl.min(),dl.max()),'flecha %.2f'%np.abs(fl).max(),'giro max/junta %.0f'%np.degrees(np.abs(np.diff(z.x[:N]+z.x[N:]*.8)).max()))
pickle.dump(O,open(SAI/'correntes.pkl','wb'))
