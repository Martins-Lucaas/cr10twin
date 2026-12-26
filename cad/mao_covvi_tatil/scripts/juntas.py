"""Referencial de cada junta: A origem, U eixo, T distal, D dorsal (convexo)."""
import numpy as np;from base import carrega
from scipy.ndimage import map_coordinates
import sdf
un=lambda v:v/np.linalg.norm(v)
o,fl,ax,no,pa,po=carrega();AX={a[0]:(np.array(a[2]),un(np.array(a[3])),a[4],a[5],a[1]) for a in ax}
def quadro(j,alvo):
    A,U=AX[j][0],AX[j][1];t=alvo-A;t=un(t-U*(t@U));return A,U,t,-np.cross(U,t)
F4=('index','middle','ring','little');PT={'index':(28,159,3),'middle':(5.5,167,3),'ring':(-16,164,6),'little':(-35,137,9)}
Q={}
for f in F4:
    Q[f,'m']=quadro(f+'proximal',AX[f+'distal'][0]);Q[f,'p']=quadro(f+'distal',np.array(PT[f],float))
Q['thumb','p']=quadro('d',np.array([112,90,10.]));Q['thumb','m']=quadro('p',AX['d'][0]);Q['thumb','r']=quadro('r',np.array([70,22,12.5]))
_c=None
def phi(P):
    global _c
    if _c is None:_c=np.load(sdf.SAI/'capa.npy')
    P=np.asarray(P,float);s=P.shape[:-1];i=((P.reshape(-1,3)-sdf.LO)/sdf.H).T;return map_coordinates(_c,i,order=1,mode='nearest').reshape(s)
def raio(q,al,s=0.):
    A,U,T,D=q;a=np.radians(al);r=np.arange(1,45,.1);v=phi(A+U*s+np.outer(r,np.cos(a)*T+np.sin(a)*D));k=np.flatnonzero(v>0);return r[k[0]] if len(k) else 99
if __name__=='__main__':
    for k,q in Q.items():
        l=[]
        for sg in(1,-1):
            s=np.arange(0,40,.1);v=phi(q[0]+np.outer(s*sg,q[1]));i=np.flatnonzero(v>0);l.append(round(s[i[0]],1) if len(i) else 99)
        print(k,'T',q[2].round(2),'D',q[3].round(2),'lado +/-',l,'r(alfa):',{a:round(float(raio(q,a)),1) for a in(150,125,105,90,80,52,20,0,-20,-40,-60,-90,-110,-130,-150)})
