"""Mão COVVI com capa: elos rígidos, sanfonas e detalhes das fotos. saida: mao.pkl {nome:(V,F)}. uso: mao.py [nomes...]"""
import sys,pickle,os
from juntas import *
import vtk;from vtk.util.numpy_support import numpy_to_vtk,vtk_to_numpy
import trimesh,fast_simplification;from base import SAI
from multiprocessing import Pool
rad=np.radians;mx=np.maximum;mn=np.minimum
def smax(a,b,k=1.5):h=mx(k-np.abs(a-b),0)/k;return mx(a,b)+h*h*k*.25
def smin(a,b,k=1.5):return -smax(-a,-b,k)
class J:
    "coordenadas de um ponto na junta: s ao longo do eixo, t distal, d dorsal"
    def __init__(s,q,P):A,U,T,D=q;X=P-A;s.s,s.t,s.d=X@U,X@T,X@D;s.r=np.hypot(s.t,s.d);s.a=np.degrees(np.arctan2(s.d,s.t))
    def ate(s,a):a=rad(a);return -s.t*np.sin(a)+s.d*np.cos(a)       # <0 : alfa em (a-180,a)
    def desde(s,a):return -s.ate(a)                                   # <0 : alfa em (a,a+180)
    def setor(s,a0,a1):return mx(s.ate(a1),s.desde(a0))               # a1-a0<180
def degrau(a,a0,a1,v0,v1):x=np.clip((a-a0)/(a1-a0),0,1);x=x*x*(3-2*x);return v0+(v1-v0)*x
# --- parametros por dedo: meia largura no lado -/+ do eixo (None = lado livre)
LAT={'index':(8.9,None),'middle':(8.9,8.9),'ring':(7.4,8.9),'little':(None,7.4)}
RB={}                                                                  # raios do nucleo da junta MCP: dorsal, palmar
for f in F4:
    q=Q[f,'m'];RB[f]=(min(raio(q,a,s) for a in(50,65,80) for s in(-4,0,4))-.9,min(raio(q,a,s) for a in(-45,-60,-75,-90) for s in(-4,0,4))-1.)
LIP={f:raio(Q[f,'m'],-42)+.5 for f in F4};LIP['little']=raio(Q['little','m'],-42)+.2
A0,A1,B0,B1=-45,82,-100,105                                            # setor do dedo e limites da palma na MCP
CR=18.3                                                                # raio do tambor da oposicao
def rb(f,a):return degrau(a,-15,48,RB[f][1],RB[f][0])
def faixa(f,s,folga):
    lo,hi=LAT[f];g=np.full(s.shape,-99.)
    if lo:g=mx(g,-s-lo-folga)
    if hi:g=mx(g,s-hi-folga)
    return g
def meia(f):lo,hi=LAT[f];lo=lo or 8.9;hi=hi or 8.9;return (hi-lo)/2,(hi+lo)/2
def nucleo(f,j,folga=0.):                                              # barril da MCP, preso na palma
    c,w=meia(f);return smax(j.r-rb(f,j.a)-folga,np.abs(j.s-c)-(w-.15)-9*(folga>0),2.5 if not folga else .01)
WP=6.4
def nucleo_p(f,j,folga=0.):                                            # barril da PIP, preso na falange proximal
    R=6.6 if f!='thumb' else degrau(j.a,-20,40,6.2,8.4);return smax(j.r-R-folga,np.abs(j.s)-(30 if folga else 12)-folga,.01)
def limites_p(f,j,jm_ang):                                             # PIP: planos do fim da proximal e do comeco da distal
    z=5.2 if f!='little' else 4.6
    prox=mx(j.t*np.cos(rad(jm_ang))+j.d*np.sin(rad(jm_ang))+z,-99)     # <0 : lado proximal
    return prox,z-j.t                                                  # <0 : lado distal
ANG={f:np.degrees(np.arctan2(Q[f,'m'][2]@Q[f,'p'][3],Q[f,'m'][2]@Q[f,'p'][2])) for f in(*F4,'thumb')}
# --- detalhes gravados na superficie (so para dentro)
def sulco(d,w,prof):x=np.clip(1-np.abs(d)/w,0,1);return prof*x*x*(3-2*x)
def seg(x,y,L):                                                        # distancia 2D a uma linha quebrada
    d=np.full(x.shape,99.)
    for (a,b),(c,e) in zip(L[:-1],L[1:]):
        u,w=c-a,e-b;k=np.clip(((x-a)*u+(y-b)*w)/(u*u+w*w),0,1);d=mn(d,np.hypot(x-a-k*u,y-b-k*w))
    return d
def curva(L,n=24):                                                     # Catmull-Rom
    L=np.array([L[0],*L,L[-1]],float);o=[]
    for i in range(1,len(L)-2):
        u=np.linspace(0,1,n,endpoint=False)[:,None];a,b,c,d=L[i-1:i+3];o.append(.5*((2*b)+(c-a)*u+(2*a-5*b+4*c-d)*u*u+(3*b-a-3*c+d)*u**3))
    return np.concatenate([*o,L[-1:]])
def dente(L,passo=17,alt=2.6):                                         # pequenos degraus ao longo do sulco, como na foto da palma
    c=curva(L);s=np.r_[0,np.cumsum(np.hypot(*np.diff(c,axis=0).T))];r=[]
    for x in np.arange(passo*.7,s[-1]-4,passo):
        i=np.searchsorted(s,x);p=c[i];u=un(c[min(i+1,len(c)-1)]-c[i-1]);n=np.array([-u[1],u[0]]);r.append(np.array([p,p+n*alt+u*1.2]))
    return [c,*r]
PALMA=[dente(L) for L in([(-37,47),(-34,41.5),(-22,45),(-8,51),(8,55.5)],[(-38,33.5),(-35,28.5),(-22,32.5),(-8,38.5),(7,43)],[(-33,20),(-20,23.5),(-7,28),(7,33)],[(-24,12.5),(-10,17),(6,22.5)])]
def pele(P):
    "superficie da luva com os relevos das fotos, gravados so para dentro"
    v=phi(P);X,Y,Z=P[...,0],P[...,1],P[...,2];m=(X<13)&(Y<62)&(Y>6)&(Z>-9)&(np.abs(v)<3)
    if m.any():
        d=np.full(int(m.sum()),99.);x,y=X[m],Y[m]
        for g in PALMA:
            for i,L in enumerate(g):d=mn(d,seg(x,y,L)+(.25 if i else 0))
        v=v.copy();v[m]+=sulco(d,1.35,1.15)
    m=(X>20)&(X<75)&(Y<62)&(Z>9)&(np.abs(v)<4)
    if m.any():
        r=np.hypot(X[m]-68,Y[m]-44);d=np.zeros(r.shape)
        for R in(18,26,34):d=mx(d,sulco(r-R,2.6,1.3)*np.clip((66-X[m])/8,0,1))
        v=v.copy();v[m]+=d
    return v
# --- partes
def f_base(P):
    v=pele(P);tira=np.full(v.shape,99.);nuc=np.full(v.shape,99.)
    for f in F4:
        j=J(Q[f,'m'],P);b0=B0 if f!='little' else -118
        c=mn(mn(j.ate(B1),j.setor(b0,b0+179)),mx(j.r-LIP[f],j.setor(-131,A0+10)));tira=mn(tira,mx(c,faixa(f,j.s,.9)))
        nuc=mn(nuc,mx(nucleo(f,j),v+.3))
    # so a regiao dos dedos (o polegar tambem passa de y=80)
    tira=mx(tira,mx(P[...,0]-41,70-P[...,1]));v=smax(v,-tira,1.2)
    v=mn(v,nuc)
    v=mx(v,-tambor(P,.3));v=mx(v,-raiz(P,.3));v=mx(v,-web(P,-1,0.));v=mx(v,-mx(mx(10.6-P[...,0],12.5-P[...,2]),P[...,1]-57))
    v=mn(v,mx(miolo(P),pele(P)))                                       # miolo parado: a raiz gira em volta e a palma nao abre buraco
    return mx(v,4.6-P[...,1])
def miolo(P,folga=0.):return mx(J(_q,P).r-np.interp(P[...,1],[33,36],[12.8,16.4])-folga,P[...,1]-58)
def rweb(y):return np.interp(y,_YW,_RW)
_YW=np.arange(5,60,2.5);_q=Q['thumb','r'];_RW=np.array([min(raio(_q,a,22.92-y) for a in(46,54,62,70,76)) for y in _YW])-1.6;_RW=np.clip(np.minimum(_RW,27-np.clip(_YW-40,0,99)*.62),CR,27)
E0,E1=44,76                                                            # faixa do dorso onde a borracha da membrana estica
def tambor(P,folga=0.):
    j=J(_q,P);R=np.where((j.a>E0-1)&(j.a<168),rweb(P[...,1]),CR);return mx(mx(mx(j.r-R-folga,5-folga-P[...,1]),(phi(P) if folga else pele(P))+(.0 if folga else .3)*(j.a>E0-1)),P[...,1]-57)
def raiz(P,folga=0.):                                                  # tudo do polegar alem do tambor
    j=J(_q,P);return mx(mx(mx(j.setor(-92,E0+folga*2),5-folga-P[...,1]),CR-1-j.r),mn(P[...,1]-57,40-folga-P[...,0]))
def web(P,k,folga=.12,n=6):                                            # k-esima dobra da membrana dorsal (-1 = todas)
    j=J(_q,P);d=(E1-E0)/n;a0,a1=(E0,E1) if k<0 else (E0+k*d,E0+(k+1)*d);v=phi(P)
    if k>=0:v=v+1.3*np.cos(np.pi*np.clip((j.a-(a0+a1)/2)/d,-.5,.5)*1.)**0*0+1.1*(2*np.abs((j.a-(a0+a1)/2)/d))**2
    if k>=0:v=smax(v,j.r-np.interp(P[...,1],[0,40,48,53,57],[99,60,34,27,21.5]),3.)
    return mx(mx(v,j.setor(a0,a1)+folga),mx(mx(rweb(P[...,1])+.15-j.r if k>=0 else CR-j.r,5-P[...,1]),P[...,1]-57))
TM=Q['thumb','m'];P0T,P1T=-27,72                                       # setor do metacarpo do polegar
RT=8.6;NW=4
def nucleo_t(j,folga=0.):return mx(j.r-RT-folga,np.abs(j.s+1)-14-folga)
def f_r(P):                                                            # raiz do polegar (gira na oposicao)
    j=J(TM,P);v=mn(tambor(P),mx(raiz(P),pele(P)));corte=mx(mn(j.setor(P0T-36,P1T+4),99),-(nucleo_t(j,.0)))   # tira o setor do metacarpo e das pregas
    v=mx(mx(v,-corte),-miolo(P,.35));return smax(v,canto(P),3.)
def canto(P):o=J(_q,P);return o.r-np.interp(P[...,1],[0,40,48,53,57],[99,60,34,27,21.5])-np.interp(o.a,[-20,5,40],[99,30,0])   # canto de cima arredondado
def f_tp(P):                                                           # metacarpo do polegar
    j=J(TM,P);q=J(Q['thumb','p'],P);v=mx(pele(P),j.setor(P0T,P1T));v=mx(v,-nucleo_t(j,.3));pr,di=limites_p('thumb',q,ANG['thumb']);v=mx(v,pr);v=mx(v,CR+.3-J(_q,P).r*1.)
    return mx(v,-nucleo_p('thumb',q,.02))
def junta(f,P):
    q=J(Q[f,'p'],P);v=smax(nucleo_p(f,q),phi(P)+.25,.8);e=phi(P)+.25
    return v+sulco(q.r-3.9,.55,.45)*(e>-1.6)+sulco(q.r-1.6,.5,.45)*(e>-1.6)
def f_td(P):q=J(Q['thumb','p'],P);pr,di=limites_p('thumb',q,ANG['thumb']);return mx(smax(phi(P)+costura(q,3.5),di,.8),-nucleo_p('thumb',q,.3))
def prega(P,k):                                                        # pregas concentricas entre a palma e o metacarpo
    j=J(TM,P);d=36/NW;a1=P0T-k*d;a0=a1-d;u=(j.a-(a0+a1)/2)/d;v=smax(phi(P)+1.6*np.clip(2*np.abs(u),0,1)**2.5,canto(P),3.)
    return mx(mx(mx(mx(v,j.setor(a0,a1)+.12),RT+.15-j.r),CR+.3-J(_q,P).r),mn(P[...,1]-57,40.3-P[...,0]))
def costura(q,c=-1.):return sulco(q.d-c,.75,.6)*(q.t>7)+sulco(q.t-9.5,.7,.45)
def f_prox(f,P):
    j=J(Q[f,'m'],P);q=J(Q[f,'p'],P);v=pele(P);v=smax(v,mx(faixa(f,j.s,0.),-99+0*v)*1.,3.);v=smax(v,j.setor(A0,A1),1.2);v=mx(v,-nucleo(f,j,.3))
    pr,di=limites_p(f,q,ANG[f]);v=smax(v,pr,.8);return mx(v,-nucleo_p(f,q,.02))
def f_dist(f,P):q=J(Q[f,'p'],P);pr,di=limites_p(f,q,ANG[f]);return mx(mx(smax(phi(P)+costura(q),di,.8),-nucleo_p(f,q,.3)),np.abs(q.s)-11)
NP=4;NM=4
def anel_p(f,k,P):                                                     # sanfona da PIP
    q=J(Q[f,'p'],P);z=5.2 if f!='little' else 4.6;h=2*z/NP;x=(k+.5)/NP;a=rad(ANG[f]*(1-x));t=q.t*np.cos(a)+q.d*np.sin(a)-(-z+h*(k+.5));u=np.abs(t)/(h/2)
    v=phi(P)-.25+1.*np.clip(u,0,1)**3;v=mx(mx(mx(v,np.abs(t)-h/2+.12),-nucleo_p(f,q,.12)),np.abs(q.s)-11 if f!='thumb' else -99);return v
def anel_m(f,k,P):                                                     # pregas da MCP: dorso e palma
    j=J(Q[f,'m'],P);r=np.full(j.s.shape,99.)
    for a,b in((B1,A1),((B0 if f!='little' else -112),A0)):
        d=(b-a)/NM;a0,a1=sorted((a+k*d,a+(k+1)*d));u=(j.a-(a0+a1)/2)/abs(d);v=smax(phi(P),j.r-rb(f,j.a)-1.9,1.)+1.2*np.clip(2*np.abs(u),0,1)**2.5;v=smax(v,mx(faixa(f,j.s,.2),-99+0*v),3.);r=mn(r,mx(mx(v,j.setor(a0,a1)+.12),rb(f,j.a)+.15-j.r))
    return mx(r,mx(-j.r+3,-99))
CONT=curva([(48,87),(48,72),(42,55),(32,38),(25.5,20),(20,13.2),(5,11.5),(-12,11.5),(-24,14),(-33,24),(-43,40),(-50,60),(-54,75),(-54,90)],12)
from shapely import Polygon,contains_xy
_PC=Polygon(np.vstack([CONT,[(-54,115),(48,115)]]))
def fora2(P,pol):x,y=P[...,0],P[...,1];d=seg(x,y,list(map(tuple,np.asarray(pol.exterior.coords))));return np.where(contains_xy(pol,x,y),-d,d)
TELA=Polygon([(10,32.8),(22.6,32.8),(22.6,59.2),(10,59.2)]).buffer(-2).buffer(2)
BOTAO=Polygon([(-10.6,29.2),(-5.2,25.2),(2.6,31.2),(2.8,36),(-2.4,40),(-10.2,34)]).buffer(-1.2).buffer(1.2)
PARAF=[(16,64.3),(-19.4,33.6),(14.9,14.8)]
EMENDA=[[(38,66),(30,68.5),(14,69.5),(-4,57),(-29,39),(-31,28)],[(28,20),(19,24),(6,27),(-4,33)]]
ESPC=1.4
def zl(Q):return np.where(Q[:,0]>0,13.,np.interp(Q[:,1],[20,45,75,95],[12.,11.,8.,6.]))
def dorso(P):return P[...,2]+4                                         # so o lado do dorso
def f_chapa(P):
    v=phi(P);m=(v<3)&(v>-1);o=np.full(v.shape,9.);Q=P[m];w=v[m];c=smax(fora2(Q,_PC),Q[:,2]+zl(Q),4.)
    for f in F4:                                                       # recorte em arco junto de cada dedo
        j=J(Q_[f],Q);lo,hi=LAT[f];k=mx(j.desde(B1+1)*-1*-1,-99.);k=j.ate(B1+1.5)*1.;fx=faixa(f,j.s,4.);c=mx(c,-mx(k,fx))
    e=np.full(w.shape,99.)
    for L in EMENDA:e=mn(e,seg(Q[:,0],Q[:,1],L))
    topo=w-ESPC+sulco(e,.55,.4);a=smax(c,topo,1.);a=mx(a,.04-w);a=mx(a,dorso(Q))
    for pol,fu in((TELA,.7),(BOTAO,.5)):a=mx(a,-mx(fora2(Q,pol)-.22,fu-w))
    for x,y in PARAF:a=mx(a,-mx(np.hypot(Q[:,0]-x,Q[:,1]-y)-1.95,.45-w))
    o[m]=a;return o
Q_={f:Q[f,'m'] for f in F4}
def fino(fun):
    def g(P):
        v=phi(P);m=(v<3)&(v>-1)&(P[...,2]<0);o=np.full(v.shape,9.);o[m]=fun(P[m],v[m]);return o
    return g
f_tela=fino(lambda Q,w:mx(mx(fora2(Q,TELA),w-1.25),.72-w))
f_botao=fino(lambda Q,w:mx(smax(fora2(Q,BOTAO),w-1.75,.6),.52-w))
def _icones(Q,w):
    x,y=-(Q[:,0]-16.3),Q[:,1]                                          # x cresce para a direita de quem olha o dorso
    tri=[(-3.6,40.5),(3.6,43.2),(1.6,35.2),(-3.6,40.5)];d=seg(x,y,tri)-.55
    bat=[(-1.8,48.3),(1.6,48.3),(1.6,50.7),(-1.8,50.7),(-1.8,48.3)];d=mn(d,seg(x,y,bat)-.36);d=mn(d,seg(x,y,[(2.2,49.1),(2.2,49.9)])-.38)
    blu=[(-1.1,54.2),(1.1,56.2),(0,57.2),(0,53.2),(1.1,54.2),(-1.1,56.2)];d=mn(d,seg(x,y,blu)-.3);return mx(mx(d,w-1.5),1.05-w)
f_icones=fino(_icones)
def f_paraf(P):
    v=phi(P);d=np.full(v.shape,9.)
    for x,y in PARAF:r=np.hypot(P[...,0]-x,P[...,1]-y);d=mn(d,mx(mx(r-1.7,-(mx(np.maximum(np.abs(P[...,0]-x),np.abs(P[...,0]-x)*.5+np.abs(P[...,1]-y)*.866)-.75,.75-v))),mx(v-1.2,.5-v)))
    return mx(d,dorso(P))
C0=np.array([0.,1.]);ELR=np.array([29.5,26.])
def anelar_(P,rx,rz):x,z=(P[...,0]-C0[0])/rx,(P[...,2]-C0[1])/rz;return (np.hypot(x,z)-1)*min(rx,rz)
def f_malha(P):                                                        # punho da luva de malha (protecao) que aparece sob a capa
    y=P[...,1];Q1=P.copy();Q1[...,1]=9.;a=np.arctan2(P[...,2]-1,P[...,0]);v=phi(Q1)+1.4;v=mx(v,anelar_(P,34,29));v=v+.35*np.cos(a*88)*1.+.12*np.cos(y*5.2);return mx(mx(v,y-4.5),1.2-y)
def f_colar(P):                                                        # anel preto escalonado do punho
    y=P[...,1];e=anelar_(P,*ELR);a=np.arctan2(P[...,2]-1,P[...,0]);v=mx(e,mx(y-1.1,-2.6-y));v=mn(v,mx(anelar_(P,*(ELR-1.8)),mx(y+2.4,-6.6-y)))
    v=mx(v,-mx(mx(np.abs(e+1.)-1.4,np.abs(y+4.5)-1.),np.abs(((a+.3)%(np.pi/2))-.8)*26-3.4))
    return mx(v,-mx(np.hypot(P[...,0],P[...,2]-1)-15,-6-y+0*v)) if False else v
def f_acopla(P):                                                       # acoplamento rapido do punho
    y=P[...,1];r=np.hypot(P[...,0],P[...,2]-1);a=np.arctan2(P[...,2]-1,P[...,0]);v=mx(r-19.6,mx(y+6.8,-10.6-y));k=np.abs(np.mod(a*24/(2*np.pi),1)-.5)*2
    b=mx(r-20.4-.7*np.sqrt(np.clip(1-k*k,0,1)),mx(y+10.4,-19.-y));v=mn(v,smax(b,-(y+18.4)-.0,.6));v=mx(v,-mx(r-7.2,y+12+0*v));an=np.mod(a+np.pi/28,np.pi/14)-np.pi/28   # 28 esferas
    v=mx(v,-(np.sqrt((an*r)**2+(r-19.4)**2+(y+8.7)**2)-1.45));return v
def f_esferas(P):
    y=P[...,1];r=np.hypot(P[...,0],P[...,2]-1);a=np.arctan2(P[...,2]-1,P[...,0]);an=np.mod(a+np.pi/28,np.pi/14)-np.pi/28;return np.sqrt((an*r)**2+(r-19.4)**2+(y+8.7)**2)-1.4
BP,BN=np.array([-39.6,14.5,2.5]),un(np.array([-.93,0.,.36]))
def _bt(P):X=P-BP;h=X@BN;return h,np.sqrt(mx((X**2).sum(-1)-h*h,0))
def f_bossa(P):h,r=_bt(P);return mx(smax(r-8.2+.35*mx(h,0),h-1.5,1.2),mx(-(phi(P)-.02),-3-h))
def f_lat(P):h,r=_bt(P);return mx(smax(r-5.6,h-3.6,1.),1.55-h)
def partes():
    D={'base':(f_base,(),(-50,3,-42),(48,112,34),.5),'polegar_base':(f_r,(),(-4,3,-24),(76,62,34),.5),'polegar_proximal':(f_tp,(),(34,8,-12),(104,84,32),.45),'polegar_distal':(f_td,(),(78,52,-10),(124,104,28),.42)}
    D.update(chapa=(f_chapa,(),(-48,9,-40),(40,112,0),.36),tela=(f_tela,(),(8,31,-34),(24,61,-14),.3),tela_icones=(f_icones,(),(10,33,-34),(23,59,-14),.17),botao=(f_botao,(),(-13,23,-34),(5,42,-20),.3),parafusos=(f_paraf,(),(-23,11,-36),(20,68,-16),.22),malha=(f_malha,(),(-42,0,-32),(46,6,34),.3),colar=(f_colar,(),(-31,-8,-28),(31,3,30),.35),acoplamento=(f_acopla,(),(-23,-20,-22),(23,-5,24),.33),esferas=(f_esferas,(),(-22,-12,-21),(22,-6,23),.24),bossa_lateral=(f_bossa,(),(-54,3,-10),(-30,26,14),.35),botao_lateral=(f_lat,(),(-54,3,-10),(-30,26,14),.3))
    for k in range(6):D[f'membrana_{k}']=(web,(k,),(10,3,-26),(66,62,12),.42)
    for k in range(NW):D[f'prega_{k}']=(prega,(k,),(20,18,-16),(88,86,32),.42)
    D['junta_polegar']=(junta,('thumb',),(68,48,-10),(106,88,28),.36)
    for k in range(NP):D[f'anel_polegar_{k}']=(anel_p,('thumb',k),(68,48,-10),(106,88,28),.38)
    G={'index':'indicador','middle':'medio','ring':'anelar','little':'mindinho'}
    for f,g in G.items():
        a,b=Q[f,'m'][0],Q[f,'p'][0];D[g+'_proximal']=(f_prox,(f,),tuple(a-[17,4,24]),tuple(b+[17,14,24]),.42);D[g+'_distal']=(f_dist,(f,),tuple(b-[14,10,16]),tuple(b+[16,48,38]),.42)
        D['junta_'+g]=(junta,(f,),tuple(b-[13,14,16]),tuple(b+[13,14,18]),.34)
        for k in range(NP):D[f'anel_{g}_{k}']=(anel_p,(f,k),tuple(b-[13,14,16]),tuple(b+[13,14,18]),.34)
        for k in range(NM):D[f'dobra_{g}_{k}']=(anel_m,(f,k),tuple(a-[17,16,28]),tuple(a+[17,16,24]),.34)
    return D
ALVO={'base':30000,'polegar_base':8000,'chapa':10000,'tela':400,'tela_icones':1200,'botao':600,'parafusos':1200,'malha':4500,'colar':2500,'acoplamento':6000,'esferas':3400,'bossa_lateral':700,'botao_lateral':700,'polegar_proximal':8000,'polegar_distal':5000}
def malha(nome):
    f,arg,lo,hi,h=partes()[nome];lo=np.array(lo,float)-1;n=np.ceil((np.array(hi)+1-lo)/h).astype(int)+1;g=[lo[i]+h*np.arange(n[i]) for i in range(3)];P=np.stack(np.meshgrid(*g,indexing='ij'),-1)
    v=(f(*arg,P) if arg and isinstance(arg[0],str) else f(P,*arg)).astype(np.float32)
    for a in range(3):
        s=[slice(None)]*3
        for e in(0,-1):s[a]=e;v[tuple(s)]=mx(v[tuple(s)],.5)
    im=vtk.vtkImageData();im.SetDimensions(*n);im.SetOrigin(*lo);im.SetSpacing(h,h,h);im.GetPointData().SetScalars(numpy_to_vtk(v.transpose(2,1,0).ravel(),deep=1));e=vtk.vtkFlyingEdges3D();e.SetInputData(im);e.SetValue(0,0.);e.ComputeNormalsOff();e.ComputeGradientsOff();e.Update();o=e.GetOutput()
    V=vtk_to_numpy(o.GetPoints().GetData()).astype(float);F=vtk_to_numpy(o.GetPolys().GetConnectivityArray()).reshape(-1,3).astype(int);m=trimesh.Trimesh(V,F);m.merge_vertices()
    q=[s for s in m.split(only_watertight=False) if abs(s.volume)>(.02 if nome.startswith(('tela','paraf','esf')) else 1.5 if nome.startswith(('anel','dobra','memb','preg','tela','paraf','esf')) else 12)];q=[max(q,key=lambda s:abs(s.volume))] if nome=='chapa' else q;m=trimesh.util.concatenate(q);n0=len(m.faces)
    al=ALVO.get(nome,5000 if nome.endswith('distal') else 6000 if nome.endswith('proximal') else 1400 if nome.startswith('junta') else 1000)
    if n0>al:
        k=m
        for f1 in(.35,.35,.6,.6,.8,.8,.8,.9,.9):                       # em etapas: so aceita passo que continua fechado
            if len(k.faces)<=al*1.02:break
            for ag in(4,2,6,1):
                V,F=fast_simplification.simplify(k.vertices.astype('f4'),k.faces,target_reduction=1-max(f1,al/len(k.faces)),agg=ag);c=trimesh.Trimesh(V,F)
                if c.is_watertight:k=c;break
        m=k
    if m.volume<0:m.invert()
    return nome,np.asarray(m.vertices),np.asarray(m.faces),n0,m.is_watertight,len(q),m.volume
if __name__=='__main__':
    nomes=[n for n in partes() if len(sys.argv)<2 or any(n.startswith(a) for a in sys.argv[1:])];R=pickle.load(open(SAI/'mao.pkl','rb')) if len(sys.argv)>1 and os.path.exists(SAI/'mao.pkl') else {}
    with Pool(10) as p:
        for n,V,F,n0,w,c,vol in p.imap_unordered(malha,nomes):R[n]=(V,F);print(n,n0,'->',len(F),'fechada' if w else 'ABERTA','corpos',c,'vol %.0f'%vol)
    pickle.dump(R,open(SAI/'mao.pkl','wb'));print('total',sum(len(f) for v,f in R.values()))
