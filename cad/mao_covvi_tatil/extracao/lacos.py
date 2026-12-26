"""Curva de cada laco livre em 21 poses e ajuste da corrente de N trechos. uso: lacos.py ../../../Teste_papel/fonte ../saida/lacos.pkl"""
import sys,pickle;sys.path.insert(0,sys.argv[1])
import render as R
from render import *
from laco import perfil,dados_trecho,CHILD,pose,anda
from scipy.optimize import least_squares
N=14
def curva(k,P,Q,L,al,q):
    l,d,_,_,U0,_,K0,_,_=dados_trecho(k);U=un(U0[0]);i=int(round(q/5));q_=anda(pose({d:q}),l,CHILD[k],Q);D=q_-P;dl=D@U;Dp=D-dl*U;c=nm(Dp);V=Dp/c;K=np.cross(U,V);K*=np.sign(K@K0[min(len(K0)-1,5*i)])
    p=perfil(np.sqrt(L*L-dl*dl),2,al,c);s=np.linspace(0,1,len(p[0]))[:,None];return P+p[0][:,None]*V+p[1][:,None]*K+s*dl*U
def ajusta(C,U,Tfim):
    "C: poses x n x 3; devolve corrente plana (eixo U) com trechos curvos; juntas i seguem a_i + r_i*s"
    P=C[0,0];t=C[0,1]-P;t=un(t-U*(t@U));b=np.cross(U,t);n=C.shape[1];ix=np.linspace(0,n-1,N+1).round().astype(int)
    X=np.stack([(C-P)@t,(C-P)@b],-1);A=X[:,ix];S=np.linspace(0,1,len(C));dl=(C[:,-1]-C[:,0])@U
    D=np.diff(A,axis=1);l=nm(D).mean(0) if False else np.linalg.norm(D,axis=2).mean(0);th=np.unwrap(np.unwrap(np.arctan2(D[...,1],D[...,0]),axis=1),axis=0)
    def cad(x):a,r=x[:N],x[N:];T=a+np.outer(S,r);return np.concatenate([np.zeros((len(S),1,2)),np.cumsum(np.stack([l*np.cos(T),l*np.sin(T)],-1),1)],1)
    pes=np.ones(N+1);pes[-1]=6;f=lambda x:((cad(x)-A)*pes[None,:,None]).ravel();z=least_squares(f,np.r_[th[0],th[-1]-th[0]]);e=np.linalg.norm(cad(z.x)-A,axis=2)
    return dict(P=P,t=t,b=b,U=U,ix=ix,l=l,a=z.x[:N],r=z.x[N:],dl=dl,X=X,erro=e.max(),fim=e[:,-1].max(),fim_q=e[:,-1])
if __name__=='__main__':
    C=colas();D=lp('monta2.pkl');reg=[];orig=R.laco3d
    def grava(k,P,Q,L,al,W):reg.append((k,np.array(P),np.array(Q),L,al,W));return orig(k,P,Q,L,al,W)
    R.laco3d=grava;O=[]
    for n in N_:
        reg.clear();pecas3d(n,C,D)
        for g in reg:
            k,P,Q,L,al,W=g;l,d,_,_,U0,*_=dados_trecho(k);U=un(U0[0]);c=np.array([curva(k,P,Q,L,al,q) for q in range(0,101,5)]);c0,_=orig(k,P,Q,L,al,W)
            z=ajusta(c,U,None);z.update(n=n,k=k,l=l,ch=CHILD[k],d=d,W=W,L=L,C=c);O.append(z)
            print(n,k,l,'->',CHILD[k],d,'L%.1f'%L,'dif open %.2f'%nm(c[0]-c0).max(),'erro %.2f fim %.2f'%(z['erro'],z['fim']),'dl %.2f..%.2f'%(z['dl'].min(),z['dl'].max()),'soma r %.1f'%np.degrees(z['r'][-1]-0),'fim_q',z['fim_q'][::4].round(2))
    pickle.dump(O,open(sys.argv[2],'wb'))
