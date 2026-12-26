"""Central, nós e PCBs flexíveis: malhas exatas das placas, fitas na rota nova do projeto. saida: ele.pkl"""
import pickle;from base import ENT,SAI
from juntas import *;import trimesh,fast_simplification,shapely
from scipy.ndimage import uniform_filter1d
Z=pickle.load(open(ENT/'pecas.pkl','rb'));GB=pickle.load(open(ENT/'gerbers.pkl','rb'));K8=pickle.load(open(ENT/'k8.pkl','rb'))
NM=['Indicador','Medio','Anelar','Mindinho','Polegar'];nn=lambda n:n.lower()
nm=lambda v:np.linalg.norm(v,axis=-1);uni=lambda v:v/nm(v)[...,None]
P={}                                                                   # nome -> dict(m=malha,elo=,cor=,mat=,t=)
FLEX,COBRE,OURO,LINHAS='#b8781c','#e6b450','#e8c45a','#9c6212'
PI='"Polyimide" (density: 1420 kg/m3)';CU='"Copper" (density: 8960 kg/m3)'
def poe(n,m,elo,cor,mat,t,des=''):P[n]=dict(m=m,elo=elo,cor=cor,mat=mat,t=t,des=des)
def tampa(s):                                                          # fecha furos planos maiores com um leque
    e=s.edges;k={tuple(x) for x in e.tolist()};nx={b:a for a,b in e.tolist() if (b,a) not in k};V=[*s.vertices];F=[*s.faces.tolist()]
    while nx:
        a=next(iter(nx));L=[a]
        while L[-1] in nx:
            b=nx.pop(L[-1])
            if b==a:break
            L.append(b)
        if len(L)>2:c=len(V);V.append(np.mean([V[i] for i in L],0));F+=[[L[i],L[(i+1)%len(L)],c] for i in range(len(L))]
    return trimesh.Trimesh(V,F,process=False)
def limpa(v,t,alvo=1.,fica=lambda s:True):
    m=trimesh.Trimesh(np.asarray(v,float).reshape(-1,3),np.asarray(t).reshape(-1,3));m.merge_vertices(digits_vertex=4);r=[]
    for s in m.split(only_watertight=False):
        if len(s.faces)<4 or not fica(s):continue
        s.update_faces(s.nondegenerate_faces())
        if not s.is_watertight:trimesh.repair.fill_holes(s)
        if not s.is_watertight:s=tampa(s)
        if alvo<1 and len(s.faces)>60:
            for al in(alvo,alvo*1.6,alvo*2.5,.55,.75):
                p,f=fast_simplification.simplify(s.vertices.astype('f4'),s.faces,target_reduction=1-min(al,.9));q=trimesh.Trimesh(p,f)
                if q.is_watertight and abs(q.volume-s.volume)<.05*abs(s.volume)+1e-4:s=q;break
        if not s.is_watertight and len(s.faces)<3000:
            try:s=s.convex_hull
            except Exception:continue
        if s.volume<0:s.invert()
        r.append(s)
    return trimesh.util.concatenate(r)
def extruda(g,z0,z1,tol=.02,passo=None,mapa=None,amin=.004):           # poligonos -> solido fechado, opcionalmente mapeado numa superficie curva
    r=[]
    g=g.simplify(tol)
    if passo:g=shapely.segmentize(g,passo)
    for p in shapely.get_parts(shapely.set_precision(g,1e-4)):
        if p.geom_type!='Polygon' or p.area<amin:continue
        t=np.array([shapely.get_coordinates(q)[:3] for q in shapely.get_parts(shapely.constrained_delaunay_triangles(p))]);V,i=np.unique(t.reshape(-1,2).round(5),axis=0,return_inverse=True);F=i.reshape(-1,3);n=len(V)
        d=V[F[:,1]]-V[F[:,0]];e=V[F[:,2]]-V[F[:,0]];F=np.where((d[:,0]*e[:,1]-d[:,1]*e[:,0]>0)[:,None],F,F[:,::-1])
        E=np.vstack([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]]);K={tuple(x) for x in E.tolist()};B=np.array([x for x in E.tolist() if (x[1],x[0]) not in K])
        A=np.vstack([np.c_[V,np.full(n,z1)],np.c_[V,np.full(n,z0)]]);m=trimesh.Trimesh(A,np.vstack([F,F[:,::-1]+n,np.c_[B[:,0]+n,B[:,1]+n,B[:,1]],np.c_[B[:,0]+n,B[:,1],B[:,0]]]),process=False)
        if not m.is_watertight:continue
        if mapa:m=trimesh.Trimesh(mapa(A),m.faces,process=False)
        if m.volume<0:m.invert()
        r.append(m)
    return trimesh.util.concatenate(r) if r else None
def fita(c,L,e=.11,u0=0.,u1=1.,sobe=0.):                               # c: centro n x3, L: vetor largura n x3
    t=np.gradient(c,axis=0);n=uni(np.cross(L,t));a=c+L*(u0-.5)+n*sobe;b=c+L*(u1-.5)+n*sobe;k=len(c);v=np.concatenate([a+n*e/2,b+n*e/2,b-n*e/2,a-n*e/2]);T=[]
    j=np.arange(k-1)
    for q in range(4):r=(q+1)%4;T+=[np.c_[q*k+j,r*k+j,r*k+j+1],np.c_[q*k+j,r*k+j+1,q*k+j+1]] if q!=2 else [np.c_[q*k+j,r*k+j,q*k+j+1],np.c_[r*k+j,r*k+j+1,q*k+j+1]]   # mesma diagonal em cima e embaixo
    T=np.vstack([*T,[[0,2*k,k],[0,3*k,2*k],[k-1,2*k-1,3*k-1],[k-1,3*k-1,4*k-1]]]);m=trimesh.Trimesh(v,T,process=False)
    if m.volume<0:m.invert()
    return m
def reduz(c,L,passo=.9):
    s=np.r_[0,np.cumsum(nm(np.diff(c,axis=0)))];k=np.r_[True,np.diff(s)>1e-6];c,L,s=c[k],L[k],s[k];x=np.linspace(0,s[-1],max(3,int(round(s[-1]/passo))+1));return np.stack([np.interp(x,s,c[:,i]) for i in range(3)],1),np.stack([np.interp(x,s,L[:,i]) for i in range(3)],1)
def lado(c,L):                                                         # face da fita voltada para fora da mao
    m=len(c)//2;t=uni(c[min(m+1,len(c)-1)]-c[m-1]);n=uni(np.cross(L[m],t));p=c[m];g=phi(p+n*1.)-phi(p-n*1.);return 1. if g>0 else -1.
TR={'A':10,'B':10,'cauda':6}
def trilhas(c,L,k):                                                    # condutores de cada ramal, como no gerber: A/B 5 linhas + 5 colunas, cauda 6
    w=nm(L[0]);n=TR[k];p=(w-.5)/(n-1);lw=.13 if n==10 else .28;return [fita(c,L,.02,(.25+p*i-lw/2)/w,(.25+p*i+lw/2)/w,s*.062) for i in range(n) for s in[lado(c,L)]]
# ---------- central (PCBA) ----------
G0={'placa':('#0c6b43','"FR4" (density: 1850 kg/m3)',['008357']),'pretos':('#1b1c20','"Epoxy" (density: 1900 kg/m3)',['181820','282828']),'chips':('#3a3b3f','"Epoxy" (density: 1900 kg/m3)',['484848','505058','707070','788878']),
 'metal':('#cfd0cc','"304 stainless"',['d0d0c8','c8c8c8','c0c0c0','c8c8d0','d8d8d8','b8b8b0']),'ouro':('#d8b850','"360 brass"',['d0b058','e8c058','d8b850','d8c080']),'travas':('#5c3a12','"LCP" (density: 1600 kg/m3)',['604838','603800']),
 'conectores':('#eadfb8','"LCP" (density: 1600 kg/m3)',['e0e0d0','e8e0d0','ffe8a8','f0f0e8','f8f8f8','e0d8c8']),'letras':('#e9e9e6','"Ink" (density: 1200 kg/m3)',['e8e8e8','e0e0e0','f0f0f0','ffffff']),'capa_bat':('#1d4a26','"Epoxy" (density: 1900 kg/m3)',['185028'])}
cm={c:(v,t) for c,v,t in pa[0]};assert set(cm)-{'e8f0f0'}==set(sum((g[2] for g in G0.values()),[])),set(cm)^set(sum((g[2] for g in G0.values()),[]))
NT=dict(placa='placa',pretos='CIs pretos',chips='CIs e indutores',metal='terminais e blindagem',ouro='pinos dourados',travas='travas dos conectores',conectores='conectores',letras='marcação dos CIs',capa_bat='porta-fusível')
CB,CP=np.array(no[0][1]),np.array(no[0][2]);cent=lambda V:np.asarray(V)@CB+CP
def leva(m,f):m=trimesh.Trimesh(f(m.vertices),m.faces,process=False);return m if m.volume>0 else trimesh.Trimesh(m.vertices,m.faces[:,::-1],process=False)
fora=lambda s:s.vertices[:,1].max()>26.2                              # os plugues soltos embaixo da placa nao fazem parte da PCBA
for g,(c,mt,q) in G0.items():poe('central_'+g,leva(trimesh.util.concatenate([limpa(*cm[k],alvo=.1 if g in('letras','metal') else .4,fica=fora) for k in q]),cent),'base',c,mt,'Central K8 já montada: '+NT[g],'Central tátil K8, placa já montada (PCBA)' if g=='placa' else '')
for d,x,y,c,q in(('d3',72.33,54.87,'#9fdcae','verde, energia'),('d4',74.13,54.87,'#a9c8f2','azul, estado'),('d5',72.33,57.67,'#f0dc93','amarelo, comunicação'),('d6',74.13,57.67,'#f0a9a2','vermelho, falha')):
    poe('led_'+d,leva(limpa(*cm['e8f0f0'],fica=lambda s:np.hypot(*(s.centroid[:2]-[x,y]))<.3),cent),'base',c,'"Epoxy" (density: 1200 kg/m3)','LED '+d.upper()+': '+q)
b=trimesh.Trimesh(np.array(cm['008357'][0]).reshape(-1,3),np.array(cm['008357'][1]).reshape(-1,3));CON=shapely.union_all([shapely.Polygon(t[:,:2]) for t in b.triangles[np.abs(b.face_normals[:,2])>.9] if abs(shapely.Polygon(t[:,:2]).area)>1e-6]).buffer(.01).buffer(-.01)
pads=K8['GTS'].intersection(K8['GTL']).intersection(CON.buffer(-.02));cob=K8['GTL'].intersection(CON.buffer(-.15)).difference(K8['GTS'])
q=[extruda(pads,-.005,.03,.05,amin=.04)];poe('central_ilhas',leva(trimesh.util.concatenate([x for x in q if x is not None]),cent),'base',OURO,CU,'Central K8 já montada: ilhas de solda')
poe('central_serigrafia',leva(trimesh.util.concatenate([extruda(K8['GTO'].intersection(CON.buffer(-.05)).difference(K8['GTS']),.012,.03,.035,amin=.01)]),cent),'base','#f3f3ef','"Ink" (density: 1200 kg/m3)','Central K8 já montada: serigrafia')
poe('central_trilhas',leva(extruda(cob.buffer(-.03).buffer(.03),-.004,.014,.08,amin=.15),cent),'base','#17895a','"Solder mask" (density: 1400 kg/m3)','Central K8 já montada: cobre sob a máscara')
# ---------- nos ----------
CN=np.array([32.3,69.2,0.]);NO=shapely.box(23.8,57.2,40.4,81.2);PD0=Z['D']['Medio']['P0'].buffer(0);LN={'Indicador':'indicador_proximal','Medio':'medio_proximal','Anelar':'anelar_proximal','Mindinho':'mindinho_proximal','Polegar':'polegar_proximal'}
MN={n:np.array(Z['rows'][i][1]) for i,n in enumerate(NM)};local=lambda m:trimesh.Trimesh(m.vertices-CN,m.faces,process=False)
G1={'chips':('#2a2b2f','"Epoxy" (density: 1900 kg/m3)',['181820','484848','505050'],.6),'metal':('#cfd0cc','"304 stainless"',['d0d0c8','c0c0c0','c8c8d0','b8b8b0','d0b058','b8c8c8'],.2),'letras':('#ece9dd','"LCP" (density: 1600 kg/m3)',['e8e0d0','ffffff'],.25)}
cn={c:(v,t) for c,v,t in pa[1]};assert set(cn)==set(sum((g[2] for g in G1.values()),[]));NOP={}
NOP['no_flex']=(local(extruda(NO.intersection(PD0.buffer(1e-3)).buffer(-.6).buffer(.6),-.11,0,.01)),FLEX,PI,'PCB flexível, região do nó')
for s,n in(('no_cobre','Medio'),('no_cobre_polegar','Polegar')):
    g=GB[n];ab=g['GTS'];x=[extruda(g['GTL'].intersection(NO.buffer(-.08)).difference(ab),0,.012,.05,amin=.05)];NOP[s]=(local(trimesh.util.concatenate(x)),'#d99a34',CU,'PCB flexível, cobre do nó sob a coverlay')
NOP['no_ilhas']=(local(extruda(GB['Medio']['GTS'].intersection(GB['Medio']['GTL']).intersection(NO.buffer(-.05)),0,.022,.04,amin=.02)),OURO,CU,'PCB flexível, ilhas de solda ENIG')
NOP['no_serigrafia']=(local(extruda(GB['Medio']['GTO'].intersection(NO),.013,.028,.02,amin=.005)),'#f4f4f0','"Ink" (density: 1200 kg/m3)','PCB flexível, serigrafia do nó')
for g,(c,mt,q,al) in G1.items():NOP['no_'+g]=(local(trimesh.util.concatenate([limpa(*cn[k],alvo=al) for k in q])),c,mt,'Componentes do nó: '+dict(chips='CIs',metal='terminais e passivos',letras='cristal e marcação')[g])
# ---------- fitas paradas (coladas) ----------
DONO={'l':[(0,'distal','A'),(1,'proximal','B'),(2,'base','B'),(5,'base','cauda'),(6,'proximal','B'),(8,'base','B')],'m':[(0,'distal','A'),(1,'proximal','B'),(4,'base','cauda'),(5,'proximal','B'),(7,'base','B')],'p':[(0,'distal','A'),(1,'r','cauda'),(2,'base','cauda'),(3,'r','B'),(6,'proximal','cauda'),(8,'proximal','B'),(10,'base','cauda')]}
def elo(n,e):return 'base' if e=='base' else 'polegar_base' if e=='r' else f'{nn(n)}_{e}'
fl={};cu={}
def suave(c,k=5):q=c.copy();q[1:-1]=uniform_filter1d(c,k,axis=0,mode='nearest')[1:-1];return q
FIM={}
from scipy.spatial import Delaunay
def chapinha(sh,z0,z1,mp,passo=.8):                                    # folha curva com malha regular
    gx=np.arange(sh.bounds[0],sh.bounds[2],passo);gy=np.arange(sh.bounds[1],sh.bounds[3],passo);a=np.stack(np.meshgrid(gx,gy,indexing='ij'),-1).reshape(-1,2);bo=shapely.get_coordinates(shapely.segmentize(sh.exterior,passo))[:-1];pt=np.vstack([bo,a[shapely.contains_xy(sh.buffer(-passo*.45),a[:,0],a[:,1])]])
    tr=Delaunay(pt).simplices;ce=pt[tr].mean(1);d=pt[tr[:,1]]-pt[tr[:,0]];e=pt[tr[:,2]]-pt[tr[:,0]];ar=d[:,0]*e[:,1]-d[:,1]*e[:,0];ok=shapely.contains_xy(sh,ce[:,0],ce[:,1])&(np.abs(ar)>1e-7);tr=np.where((ar>0)[:,None],tr,tr[:,::-1])[ok];n=len(pt)
    E=np.vstack([tr[:,[0,1]],tr[:,[1,2]],tr[:,[2,0]]]);K={tuple(x) for x in E.tolist()};B=np.array([x for x in E.tolist() if (x[1],x[0]) not in K]);A=np.vstack([np.c_[pt,np.full(n,z1)],np.c_[pt,np.full(n,z0)]])
    m=trimesh.Trimesh(mp(A),np.vstack([tr,tr[:,::-1]+n,np.c_[B[:,0]+n,B[:,1]+n,B[:,1]],np.c_[B[:,0]+n,B[:,1],B[:,0]]]),process=False)
    if m.volume<0:m.invert()
    return m
PT={n:[] for n in NM}                                                 # pontas dos lacos livres
LB={}
for o in pickle.load(open(ENT/'correntes.pkl','rb')):
    if o['l']=='b' and nm(o['P'])>0 and abs(o['W']-3.5)>.1:LB[o['n']]=o
    PT[o['n']]+=[o['P'],o['P']+o['t']*o['X'][0,-1,0]+o['b']*o['X'][0,-1,1]+o['U']*o['dl']*12]
def gruda(n,c):                                                        # encosta as pontas da fita colada nas pontas do laco
    for ix in(0,-1):
        d=np.array(PT[n])-c[ix];q=nm(d);j=q.argmin()
        if q[j]<2:c=c+d[j]*np.exp(-(nm(c-c[ix])/3)**2)[:,None]
    return c
def reta(c,w):                                                         # largura sempre perpendicular ao caminho
    t=uni(np.gradient(c,axis=0));return nm(w)[:,None]*uni(w-t*(w*t).sum(1)[:,None])
def dobra(c,w):                                                        # quanto a borda anda para tras (0 = lisa)
    c,w=reduz(c,w);m=np.diff(c,axis=0);return sum(np.clip(.25-(uni(m)*np.diff(c+a*w,axis=0)).sum(1)/nm(m),0,9).sum() for a in(-.5,.5))
def ponte(c,w,t0,t1):return min((ponte1(c,w,t0,t1,f) for f in(1.1,.8,.5,1.4,1.8,2.3)),key=lambda q:dobra(*q))
def ponte1(c,w,t0,t1,f,k=13):                                             # sai do trecho colado e entra no laco girando a largura
    s=np.linspace(0,1,k)[:,None];L=nm(c[-1]-c[0])*f;H=(2*s**3-3*s**2+1)*c[0]+(s**3-2*s**2+s)*L*t0+(3*s**2-2*s**3)*c[-1]+(s**3-s**2)*L*t1
    a=np.arccos(np.clip(uni(w[0])@uni(w[-1]),-1,1));q=3*s**2-2*s**3;v=(np.sin((1-q)*a)*uni(w[0])+np.sin(q*a)*uni(w[-1]))/np.sin(a) if a>.05 else uni(w[-1])+0*s;return H,reta(H,v*nm(w[0]))
for n in NM:
    M=MN[n];X=lambda p:(p-M[:3,3])@M[:3,:3];Y=lambda p:p@M[:3,:3].T+M[:3,3]
    for i,e,k in DONO['p' if n=='Polegar' else 'm' if n=='Mindinho' else 'l']:
        t,c,w,N=Z['R'][n][i];c=np.array(c);w=np.array(w)
        if e=='proximal' and k=='B' and i==1:                          # sai pela borda do no e desce rente ao dedo
            a=X(c);sg=np.sign(a[0,0]);m=(np.abs(a[:,1])<12.4)&(a[:,2]>-6);b=a.copy();b[m,0]=sg*np.maximum(np.abs(b[m,0]),8.35+.25*np.clip(-b[m,2],0,1.2));b=np.vstack([[sg*8.0,a[0,1],-.06],[sg*8.3,a[0,1],-.1],b[3:]]);w=np.vstack([w[:2],w[3:]]);c=Y(suave(b,7))
        c=gruda(n,c);pl=n!='Polegar'
        if pl and k=='B' and e=='proximal' and i>1:                    # do ramo do no para o laco da palma
            o=LB[n];d=o['X'][0,-1]-o['X'][0,-2];q=FIM[n,1];c=np.vstack([q[0][-1:],c[-1:]]);w=np.vstack([q[1][-1:],w[-1:]*np.sign(w[-1]@q[1][-1]) if abs(uni(w[-1:])[0]@uni(q[1][-1:])[0])>.05 else w[-1:]]);c,w=ponte(c,w,uni(FIM[n,1][0][-1]-FIM[n,1][0][-3]),-uni(o['t']*d[0]+o['b']*d[1]))
        elif n=='Mindinho' and i==7:
            o=LB[n];FT=uni(c[-1]-c[-3]);d=o['X'][0,1]-o['X'][0,0];c,w=ponte(c,w,-uni(o['t']*d[0]+o['b']*d[1]),uni(c[-1]-c[-3]))
        elif pl and k=='B' and e=='base':
            if i==8:continue                                           # 1 a 2 mm: a propria fita da folha ja comeca no laco
            u=LB[n]['U']*LB[n]['W'];u=u*np.sign(u@w[0]);x=np.clip(nm(c-c[0])/3.5,0,1)[:,None];x=3*x**2-2*x**3;w=uni(u*(1-x)+w*x)*nm(w)[:,None]
        if pl and i==1:q=nm(np.diff(c,axis=0))[::-1].cumsum()[::-1]>2.6;c,w=c[:-1][q],w[:-1][q]     # a torcao comeca 2,6 mm antes da borda
        w=reta(c,w);FIM[n,i]=(c,w);c,w=reduz(c,w)
        fl.setdefault((n,e),[]).append(fita(c,w));c,w=reduz(c,w,1.3);cu.setdefault(elo(n,e),[]).extend(trilhas(c,w,k))
# ---------- folhas sensoras: metade ligada a fita por fora, a outra dobrada por baixo ----------
def grad(p,h=.3):return uni(np.stack([phi(p+np.eye(3)[i]*h)-phi(p-np.eye(3)[i]*h) for i in range(3)],-1))
def pousa(p,alt):
    for _ in range(6):g=grad(p);p=p-g*(phi(p)-alt)[...,None]
    return p,g
def anda(p,d,s,alt,passo=.5):                                          # caminha s mm na superficie a partir de p na direcao d
    o=[p];g=[grad(p)];k=int(np.ceil(abs(s)/passo));d=d*np.sign(s)
    for _ in range(k):
        n=g[-1];t=uni(d-n*(d*n).sum(-1)[...,None]);q,n=pousa(o[-1]+t*abs(s)/k,alt);d=uni(q-o[-1]);o.append(q);g.append(n)
    return np.array(o),np.array(g)

from scipy.interpolate import RegularGridInterpolator as RI
from vsen import antigo
def folha(n,k):                                                        # mapa (u ao longo da fita, v a direita, h para fora) -> mao
    i=0 if k=='A' else 3 if n=='Polegar' else 7 if n=='Mindinho' else 2
    c,w=FIM[n,i];T=FT if (n,i)==('Mindinho',7) else uni(c[-1]-c[-3]);alt=.42;p,g=pousa(c[-1][None],alt);T=uni(T-g[0]*(T@g[0]));R=np.cross(T,g[0])
    v0,v1=(-14.4,2.6) if k=='A' or n=='Mindinho' else (-2.6,14.4)
    U=np.linspace(0,17.5,36);A,_=anda(p[0][None],T[None],17.5,alt);A=A[:,0];s=np.r_[0,np.cumsum(nm(np.diff(A,axis=0)))];s*=17.5/s[-1];A=np.stack([np.interp(U,s,A[:,j]) for j in range(3)],1)
    o1,g1=anda(A,np.repeat(R[None],36,0),v1,alt);o0,g0=anda(A,np.repeat(R[None],36,0),v0,alt);s=np.r_[np.linspace(v0,0,len(o0))[:-1],np.linspace(0,v1,len(o1))]
    o=np.concatenate([o0[:0:-1],o1]);g=np.concatenate([g0[:0:-1],g1]);f=RI((s,U),o,bounds_error=False,fill_value=None);h=RI((s,U),g,bounds_error=False,fill_value=None)
    return (lambda q:f(np.c_[q[:,1],q[:,0]])+uni(h(np.c_[q[:,1],q[:,0]]))*q[:,2:]),v0,v1
velho={};TX=['sensor,elo,i,j,x_mm,y_mm,z_mm,nx,ny,nz']                      # taxel = cruzamento das barras: i ao longo da fita, j atravessado, passo 2,6 mm, 1,8 x 1,8 mm
EX=lambda p:(-p[0],p[2],p[1])                                          # mao -> eixos do projeto
for g,k,V,F in Z['obj']:
    if k=='sensor':velho.setdefault(g,[]).append(np.array(V).mean(0))
for n in NM:
    for k in 'AB':
        mp,v0,v1=folha(n,k);e=elo(n,'distal' if k=='A' else 'r' if n=='Polegar' else 'base');r=antigo(n if n!='Polegar' else 'Medio','A' if v0<-10 else 'B')
        m=chapinha(shapely.box(0,v0,17.5,v1).buffer(-.8).buffer(.8,quad_segs=4),-.36,0,mp);qd='na ponta' if k=='A' else 'na palma'
        poe(f'sensor_{k.lower()}_{nn(n)}',m,e,FLEX,PI,f'PCB flexível do {nn(n)}: sensor {k}, {qd}')
        for i in range(5):
            for j in range(5):
                q=np.array([[2.1+2.6*i,(-11.1 if v0<-10 else .7)+2.6*j,0.]]);a_,b_=mp(q)[0],mp(q+[0,0,1.])[0];TX.append(f'{k.lower()}_{nn(n)},{e},{i},{j},'+','.join(f'{x:.4f}' for x in(*EX(a_),*EX(uni(b_-a_)))))
        half=shapely.box(.05,v0+.1,17.45,v1-.1);bar=extruda(r['GBL'].intersection(half),0,.012,.03,.9,mp,.05);lin=extruda(r['GTL'].intersection(half),.0,.03,.03,1.2,mp,.01);ce=mp(np.array([[8.75,(v0+v1)/2,0.]]))[0]
        poe(f'eletrodos_{k.lower()}_{nn(n)}',bar,e,LINHAS,CU,f'PCB flexível do {nn(n)}: eletrodos do sensor {k}');cu.setdefault(e,[]).append(lin)
        L=[(g,round(float(nm(x-ce)),1)) for g,l in velho.items() for x in l];L=sorted(L,key=lambda x:x[1])[:1];print(n,k,'centro',ce.round(1),'modelo do projeto a',L,'fechada',m.is_watertight,'eletrodos',len(bar.faces),flush=True)
# ---------- reforço de poliimida nas pontas que entram em J6..J10 ----------
for n,i in(('Indicador',5),('Medio',5),('Anelar',5),('Mindinho',4),('Polegar',10)):
    c,w=FIM[n,i];s=np.r_[0,np.cumsum(nm(np.diff(c,axis=0)))];k=s>s[-1]-4.;c2,w2=reduz(c[k],w[k],1.);t=np.gradient(c2,axis=0);N=uni(np.cross(w2,t));sg=np.sign((N@CB[2]).mean());P.setdefault('reforcos',dict(m=[],elo='base',cor='#8a5210',mat=PI,t='Reforços de poliimida nas pontas das fitas',des=''))['m'].append(fita(c2,w2,.225,sobe=sg*(.055+.1125)))
P['reforcos']['m']=trimesh.util.concatenate(P['reforcos']['m'])
# ---------- espumas sob os nos e a central (sugestao minha; nao estao nos arquivos da tese) ----------
from mao import f_chapa,f_tela
def bloco(org,B,x0,x1,y0,y1,zt,sup,fmin=.35,passo=1.1,zmax=9.):        # B: linhas = eixos locais; desce ate a superficie
    x=np.linspace(x0,x1,int((x1-x0)/passo)+2);y=np.linspace(y0,y1,int((y1-y0)/passo)+2);z=np.arange(zt-fmin,zt-zmax,-.06);G=np.stack(np.meshgrid(x,y,z,indexing='ij'),-1);v=sup(G.reshape(-1,3)@B+org).reshape(G.shape[:3]);h=v<.04;i=np.where(h.any(2),h.argmax(2),len(z)-1);zb=z[i]
    nx,ny=len(x),len(y);t=np.stack(np.meshgrid(x,y,indexing='ij'),-1).reshape(-1,2);A=np.vstack([np.c_[t,np.full(len(t),zt)],np.c_[t,zb.ravel()]]);I=np.arange(nx*ny).reshape(nx,ny);a,b,c,d=I[:-1,:-1].ravel(),I[1:,:-1].ravel(),I[1:,1:].ravel(),I[:-1,1:].ravel();F=np.vstack([np.c_[a,b,c],np.c_[a,c,d]]);bd=np.r_[I[:,0],I[-1,1:],I[-2::-1,-1],I[0,-2:0:-1]];b2=np.roll(bd,-1);n=nx*ny
    m=trimesh.Trimesh(A@B+org,np.vstack([F,F[:,::-1]+n,np.c_[bd+n,b2+n,b2],np.c_[bd+n,b2,bd]]),process=False)
    if m.volume<0:m.invert()
    return m,(zt-zb).min(),(zt-zb).max()
ESP='"Flame-retardant silicone foam" (density: 240 kg/m3)';UL='Silicone antichama UL 94 V-0'
for n in NM:
    M=MN[n];m,a,b=bloco(M[:3,3],M[:3,:3].T,-5.6,5.6,-10.4,10.4,-.12,phi);poe('espuma_'+nn(n),m,LN[n],'#1a1b1d',ESP,f'Espuma adesiva sob o nó do {nn(n)}',UL);print('espuma',n,'%.1f a %.1f mm'%(a,b))
sup=lambda Q:np.minimum(np.minimum(phi(Q),f_chapa(Q)),f_tela(Q))
oc=[]                                                                  # o que ha embaixo da central
for c,(v,t) in cm.items():
    x=trimesh.Trimesh(np.array(v).reshape(-1,3),np.array(t).reshape(-1,3));x.merge_vertices()
    for q in x.split(only_watertight=False):
        if q.bounds[0][2]<-.86:oc.append(shapely.box(*(q.bounds[0][:2]-.5),*(q.bounds[1][:2]+.5)))
livre=CON.buffer(-1.).difference(shapely.union_all(oc));cand=[]
for lx,ly in((9,7),(7,9),(7,6),(6,7),(5,6),(6,5),(5,5),(4,7),(7,4),(3.4,8),(8,3.4),(4,4)):
    for x in np.arange(20,75-lx,.7):
        for y in np.arange(26,59-ly,.7):
            if livre.contains(shapely.box(x,y,x+lx,y+ly)):cand.append((x,y,lx,ly))
esc=[];
for al in((22,30),(72,34),(22,57),(73,57),(47,42),(36,29),(60,27),(48,57)):
    q=[c for c in cand if all(shapely.box(c[0],c[1],c[0]+c[2],c[1]+c[3]).distance(shapely.box(e[0],e[1],e[0]+e[2],e[1]+e[3]))>2 for e in esc)]
    if q:
        c=min(q,key=lambda c:np.hypot(c[0]+c[2]/2-al[0],c[1]+c[3]/2-al[1])-.6*(c[2]*c[3])**.5)
        if np.hypot(c[0]+c[2]/2-al[0],c[1]+c[3]/2-al[1])<14:esc.append(c)
r=[]
for x,y,lx,ly in esc:
    m,a,b=bloco(CP,CB,x,x+lx,y,y+ly,-.84,sup,fmin=.4);r.append(m);print('espuma central',round(x,1),round(y,1),lx,ly,'%.1f a %.1f mm'%(a,b))
poe('espumas_central',trimesh.util.concatenate(r),'base','#1a1b1d',ESP,'Espumas adesivas sob a central',UL)
for (n,e),q in fl.items():poe(f'fita_{nn(n)}_{"raiz" if e=="r" else "palma" if e=="base" else e}',trimesh.util.concatenate(q),elo(n,e),FLEX,PI,f'PCB flexível do {nn(n)}: fita no '+{'r':'pé do polegar','base':'dorso e palma','proximal':'primeiro segmento','distal':'segundo segmento'}[e])
for e,q in cu.items():poe('cobre_'+e,trimesh.util.concatenate(q),e,COBRE,CU,'PCBs flexíveis: condutores em '+e.replace('_',' '))
open(SAI/'taxels.csv','w',newline='\n').write('\n'.join(TX)+'\n')
pickle.dump(dict(P=P,NOP=NOP,MN=MN,LN=LN),open(SAI/'ele.pkl','wb'))
print({k:len(v['m'].faces) for k,v in P.items()});print({k:len(v[0].faces) for k,v in NOP.items()});print('total',sum(len(v['m'].faces) for v in P.values()),'+5x',sum(len(v[0].faces) for v in NOP.values()),'abertas',[k for k,v in P.items() if not v['m'].is_watertight],[k for k,v in NOP.items() if not v[0].is_watertight])
