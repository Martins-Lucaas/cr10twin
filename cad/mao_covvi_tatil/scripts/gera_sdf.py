"""Escreve os modelos e mundos do Gazebo a partir da montagem em texto (partdown/) e das malhas.
uso: gera_sdf.py [pasta com *.part.txt, main.asm.txt e *.stl.txt]   sem argumento: usa partdown/ e as malhas ja gravadas"""
import sys,re,json,base64,numpy as np,trimesh
from pathlib import Path
from scipy.spatial.transform import Rotation as Ro
from base import RAIZ,ENT
P=Path(sys.argv[1]) if len(sys.argv)>1 else RAIZ/'partdown';MO=RAIZ/'modelo';NOME='mao_covvi_tatil';M=MO/NOME/'meshes'
for d in(M/'lacos',M/'colisao',MO/(NOME+'_leve')):d.mkdir(parents=True,exist_ok=True)
ST=np.dtype([('n','<f4',3),('v','<f4',(3,3)),('a','<u2')])
def grava(f,t):                                                        # com normais: o leitor de STL do Gazebo usa as do arquivo
    t=np.asarray(t,'<f4');n=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]);a=np.zeros(len(t),ST);a['v']=t;a['n']=n/np.maximum(np.linalg.norm(n,axis=1),1e-20)[:,None]
    f.write_bytes(bytes(80)+np.uint32(len(t)).tobytes()+a.tobytes())
for f in P.glob('*.stl.txt'):grava(M/f.name[:-4],np.frombuffer(base64.b64decode(f.read_text())[84:],ST)['v'])
# ---------- montagem em texto ----------
num=lambda s:np.array([float(x.replace('mm','')) for x in s.split(',')])
def quadro(o,z,x):
    T=np.eye(4);z=z/np.linalg.norm(z);x=x-z*(x@z);x/=np.linalg.norm(x);T[:3,:3]=np.stack([x,np.cross(z,x),z],1);T[:3,3]=o;return T
PE={}
for f in P.glob('*.part.txt'):
    s=f.read_text(encoding='utf8');PE[f.name[:-9]]=dict(titulo=re.search(r'part "(.*?)"',s)[1],mat=re.search(r'material "(.*?)"',s)[1],rho=re.search(r'density: ([\d.]+)',s),cor=re.search(r'\n  color "(#\w+)"',s)[1],
        q={m[0]:quadro(*map(num,m[1:])) for m in re.findall(r'frame (\w+) = place\(origin: \[(.*?)\], z: \[(.*?)\], x: \[(.*?)\]\)',s) if f.name!='trecho.part.txt'})
RHO={'6061-T6':2700,'304 stainless':8000,'360 brass':8500}              # materiais citados so pelo nome na montagem
A=(P/'main.asm.txt').read_text(encoding='utf8');USO={};JU=[]
for n,p,arg in re.findall(r'use (\w+) = part\("(\w+)\.part"(.*?)\)\n',A):
    k=dict(re.findall(r'(\w+): (-?[\d.]+)',arg));c=int(k.pop('copies',1))
    for i in range(c):USO[f'{n}[{i}]' if c>1 else n]=(p,{a:float(b) for a,b in k.items()})
for n,t,a,b,r in re.findall(r'joint (\w+) = (revolute|fixed)\(([\w\[\].]+), ([\w\[\].]+), (.*)\)\n',A):
    g=lambda c,d=0.:float(m[1]) if (m:=re.search(c+r': (-?[\d.]+)',r)) else d
    JU.append(dict(n=n,t=t,pai=a.rsplit('.',1),fi=b.rsplit('.',1),ate=float(re.search(r'limit: 0\.\.([\d.]+)',r)[1]) if 'limit' in r else None,mim=re.search(r'follows: (\w+)',r)[1] if 'follows' in r else None,raz=g('ratio',1.),at=g('at')))
def q_(u,f):
    p,k=USO[u]
    if p!='trecho':return PE[p]['q'][f]
    return quadro(*(np.array(v,float) for v in(([0,0,0] if f=='inicio' else [k['corda'],0,k.get('desvio',0)]),[0,0,1],[1,0,0])))
def monta(m):                                                          # matriz de cada peca; m = angulo (graus) dos motores
    T={'base':np.eye(4)}
    for j in JU:                                                       # o arquivo ja lista pai antes de filho
        x=0 if j['t']=='fixed' else j['at']+(j['raz']*m.get(j['mim'],0) if j['mim'] else m.get(j['n'],0));R=np.eye(4);R[:3,:3]=Ro.from_euler('z',x,degrees=True).as_matrix()
        T[j['fi'][0]]=T[j['pai'][0]]@q_(*j['pai'])@R@np.linalg.inv(q_(*j['fi']))
    return T
T0=monta({});MOV={j['fi'][0]:j for j in JU if j['t']=='revolute'};ELO={'base':'base'}
for j in JU:ELO[j['fi'][0]]=j['fi'][0] if j['fi'][0] in MOV else ELO[j['pai'][0]]
assert set(ELO)==set(USO),set(USO)^set(ELO)
RIG=['base']+[n for n in MOV if n.startswith('polegar') or n.endswith(('proximal','distal'))];assert len(RIG)==12
# nome da peca no modelo: as copias da placa do no levam o dedo no lugar do indice
VN={j['fi'][0]:j['n'][5:] if '[' in j['fi'][0] else j['fi'][0] for j in JU};VN['base']='base'
# ---------- trechos dos lacos ----------
def trecho(k):
    c,f,w,d=k['corda'],k['flecha'],k['largura'],k.get('desvio',0);r=(c*c/4+f*f)/(2*abs(f));a=np.arcsin(min(1,c/2/r));a=a if abs(f)<=r else np.pi-a;s=np.linspace(-a,a,9);g=np.sign(f)
    C=np.stack([c/2+r*np.sin(s),g*(r*np.cos(s)-(r-abs(f)))],1);N=np.stack([np.sin(s),g*np.cos(s)],1)
    def tira(z0,z1,e):
        q=[np.c_[C+N*e/2*x,np.full(9,z)] for x,z in((1,z0),(1,z1),(-1,z1),(-1,z0))];F=[]
        for i in range(4):a_,b_=q[i],q[(i+1)%4];F+=[np.stack([a_[:-1],b_[:-1],b_[1:]],1),np.stack([a_[:-1],b_[1:],a_[1:]],1)]
        for z in(0,-1):F+=[np.array([[q[0][z],q[1][z],q[2][z]],[q[0][z],q[2][z],q[3][z]]])[:,::1 if z else -1]]
        t=np.concatenate(F);v=np.einsum('ij,ij->i',t[:,0],np.cross(t[:,1],t[:,2])).sum();return t if v>0 else t[:,::-1]
    n=int(k.get('trilhas',10));p=(w-.5)/(n-1);return tira(-w/2,w/2,.11),np.concatenate([tira(z:=.25-p/4-w/2+p*i,z+p/2,.14) for i in range(n)])
# ---------- massas ----------
def solido(t,rho):                                                     # t em mm -> kg, centro (m), inercia no centro (kg m2)
    m=trimesh.Trimesh(np.asarray(t,float).reshape(-1,3)*1e-3,np.arange(3*len(t)).reshape(-1,3),process=False);m.density=rho;q=m.mass_properties;return float(q['mass']),np.array(q['center_mass']),np.array(q['inertia'])
def junta_(L):
    m=sum(x[0] for x in L);c=sum(x[0]*x[1] for x in L)/m;I=sum(i+k*((c-r)@(c-r)*np.eye(3)-np.outer(c-r,c-r)) for k,r,i in L);return m,c,I
le=lambda f:np.frombuffer(f.read_bytes()[84:],ST)['v'].astype(float)
VIS={};MAS={};MALHA={}
for u,(p,k) in USO.items():
    e=ELO[u];X=np.linalg.inv(T0[e])@T0[u];d=PE[p];rho=float(d['rho'][1]) if d['rho'] else RHO[d['mat']]
    if p=='trecho':
        a,b=trecho(k);grava(M/f'lacos/{u}.stl',a);grava(M/f'lacos/{u}_cobre.stl',b);VIS[e]=[(u,f'lacos/{u}.stl',X,d['cor'],d['mat']),(u+'_cobre',f'lacos/{u}_cobre.stl',X,'#e6b450','Copper')];MAS.setdefault(e,[]).append(solido(a,rho));continue
    if p not in MALHA:MALHA[p]=le(M/f'{p}.stl')
    VIS.setdefault(e,[]).append((VN[u],f'{p}.stl',X,d['cor'],d['mat']));t=MALHA[p]@X[:3,:3].T+X[:3,3];MAS.setdefault(e,[]).append(solido(t,rho))
MAS={e:junta_(L) for e,L in MAS.items()}
TOTAL=sum(m for m,_,_ in MAS.values())
# ponytail: piso de inercia nos elos sem funcao mecanica (pregas e lacos, ate 0,002 g); sem ele o passo de 1 ms fica instavel
IMIN=2e-9;MMIN=1e-5
for e in MAS:
    if e not in RIG:m,c,I=MAS[e];MAS[e]=(max(m,MMIN),c,I+np.eye(3)*IMIN)
# ---------- colisao ----------
def casco(t,n=400):                                                    # casco convexo leve: pontos extremos em n direcoes
    V=t.reshape(-1,3);i=np.arange(n)+.5;a=np.arccos(1-2*i/n);b=np.pi*(1+5**.5)*i;D=np.stack([np.cos(b)*np.sin(a),np.sin(b)*np.sin(a),np.cos(a)],1);h=trimesh.convex.convex_hull(V[np.unique((V@D.T).argmax(0))]);return h
COL={e:[] for e in RIG};SB=np.concatenate([MALHA[p].reshape(-1,3) for p in USO if p.startswith('sensor_b_') and ELO[p]=='base'])
for i,(a,b,c,d,e,f) in enumerate(json.loads((ENT/'palma.json').read_text())):
    k=SB[(SB[:,0]>a-1)&(SB[:,0]<b+1)&(SB[:,2]>e-1)&(SB[:,2]<f+1),1];d=max(c+1,min(d,k.min()-.05)) if len(k) else d   # a caixa fica atras da folha sensora, senao o taxel nunca sente
    COL['base'].append((f'col_palma_{i}',f'<box><size>{(b-a)/1e3:.4f} {(d-c)/1e3:.4f} {(f-e)/1e3:.4f}</size></box>',((a+b)/2e3,(c+d)/2e3,(e+f)/2e3),.9))
for p in[r for r in RIG if r not in('base','polegar_base')]+[u for u in USO if u.startswith('sensor_')]:
    z=MALHA[p][...,2];nf=5 if p.endswith('proximal') else 1;bz=np.linspace(z.min(),z.max(),nf+1)                       # o primeiro segmento e concavo: fatias ao longo do dedo
    for i in range(nf):
        k=p+(f'_{i}' if nf>1 else '');h=casco(MALHA[p][(z.max(1)>=bz[i])&(z.min(1)<=bz[i+1])]);grava(M/f'colisao/{k}.stl',h.triangles);COL[ELO[p]].append((f'col_{k}',f'<mesh optimization="convex_hull"><uri>model://{NOME}/meshes/colisao/{k}.stl</uri><scale>0.001 0.001 0.001</scale></mesh>',(0,0,0),.9 if 'sensor' not in p else .4))
# ---------- motores ----------
t=json.loads((RAIZ/'partdown/try_it.tab.txt').read_text(encoding='utf8'));PAS=[s for s in t['scenes'][0]['steps'] if 'drive' in s];v1=lambda s:float(str(s).split()[0])
MOT=[j for j in JU if j['ate']];TQ={s['drive']:v1(s['most']) for s in PAS if v1(s['to'])>0};W0=150.                       # rad/s da malha de posicao
def refletida(d,so=None):                                              # inercia vista pelo motor d, com tudo o que ele arrasta
    h=1e-3;X=monta({d:np.degrees(h)});s=0
    for e,(m,c,I) in MAS.items():
        if so and e not in so:continue
        R=X[e]@np.linalg.inv(T0[e]);c0=T0[e][:3,:3]@c+T0[e][:3,3]/1e3;v=(R[:3,:3]@c0+R[:3,3]/1e3-c0)/h;w=Ro.from_matrix(R[:3,:3]).as_rotvec()/h;I0=T0[e][:3,:3]@I@T0[e][:3,:3].T;s+=m*(v@v)+w@I0@w
    return s
# ---------- escrita ----------
f6=lambda v:' '.join(f'{x:.6g}' for x in v)
def pose(X):return f6([*(X[:3,3]/1e3),*Ro.from_matrix(X[:3,:3]).as_euler('xyz')])
BR={'Copper':.6,'Glass':.8,'6061-T6':.5,'304 stainless':.6,'360 brass':.6,'Epoxy':.3,'FR4':.25,'Polyimide':.35}
def visual(n,a,X,cor,mat):
    c=' '.join(f'{int(cor[i:i+2],16)/255:.3f}' for i in(1,3,5));s=BR.get(mat,.06)
    return f'<visual name="{n}"><pose>{pose(X)}</pose><geometry><mesh><uri>model://{NOME}/meshes/{a}</uri><scale>0.001 0.001 0.001</scale></mesh></geometry><material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse><specular>{s} {s} {s} 1</specular></material></visual>'
def elo(e,comp):
    m,c,I=MAS[e];o=[f'<link name="{e}">',f'<pose>{pose(T0[e])}</pose>',f'<inertial><pose>{f6(c)} 0 0 0</pose><mass>{m:.6g}</mass><inertia>'+''.join(f'<{k}>{I[i,j]:.6g}</{k}>' for k,i,j in(('ixx',0,0),('ixy',0,1),('ixz',0,2),('iyy',1,1),('iyz',1,2),('izz',2,2)))+'</inertia></inertial>']
    o+=[visual(*v) for v in VIS[e]]
    for n,g,p,mu in COL.get(e,[]):o.append(f'<collision name="{n}"><pose>{f6(p)} 0 0 0</pose><geometry>{g}</geometry><surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode><bullet><friction>{mu}</friction><friction2>{mu}</friction2></bullet></friction></surface></collision>')
    if e not in RIG:o.append(f'<collision name="vazia"><pose>{f6(c)} 0 0 0</pose><geometry><sphere><radius>0.0001</radius></sphere></geometry><surface><contact><collide_bitmask>0</collide_bitmask></contact></surface></collision>')   # o bullet-featherstone exige uma colisao por elo
    for n,*_ in COL.get(e,[]):
        if n.startswith('col_sensor_'):s=n[11:];o.append(f'<sensor name="toque_{s}" type="contact"><always_on>1</always_on><update_rate>1000</update_rate><contact><collision>{n}</collision><topic>/mao/toque/{s}</topic></contact></sensor>')
    return '\n      '.join(o)+'\n    </link>'
def junta(j,comp):
    u,f=j['fi'];Q=q_(u,f);ax=Q[:3,2];mim=j['mim'] and comp;up=np.radians(j['ate']) if j['ate'] else j['raz']*np.radians(next(m['ate'] for m in MOT if m['n']==j['mim']));lo,hi=sorted((0,up))
    if j['ate'] or not comp:lim=f'<limit><lower>{lo:.6g}</lower><upper>{hi:.6g}</upper><effort>{TQ[j["mim"] or j["n"]]}</effort><velocity>3</velocity></limit><dynamics><damping>0.0002</damping><friction>0.004</friction></dynamics>'
    else:lim=f'<limit><lower>{lo-.01:.6g}</lower><upper>{hi+.01:.6g}</upper></limit><dynamics><damping>1e-7</damping></dynamics>'
    m=f'<mimic joint="{j["mim"]}" axis="axis"><multiplier>{j["raz"]:.6f}</multiplier><offset>0</offset><reference>0</reference></mimic>' if mim else ''
    return f'<joint name="{j["n"]}" type="revolute"><parent>{ELO[j["pai"][0]]}</parent><child>{u}</child><pose relative_to="{u}">{f6(Q[:3,3]/1e3)} 0 0 0</pose><axis><xyz>{" ".join(f"{x:.9f}" for x in ax)}</xyz>{m}{lim}</axis></joint>'
def controle(comp):
    J=MOT if comp else [j for j in JU if j['fi'][0] in RIG and j['t']=='revolute'];o=['<plugin filename="gz-sim-joint-trajectory-controller-system" name="gz::sim::systems::JointTrajectoryController">','<topic>/mao/trajetoria</topic>']
    G=[]
    for j in J:I=refletida(j['mim'] or j['n'],None if comp else RIG);t=TQ[j['mim'] or j['n']]*(1 if comp else .5);G.append((j['n'],I*W0*W0,2*I*W0,t))
    o+=[f'<joint_name>{g[0]}</joint_name>' for g in G]
    for k,i in(('position_p_gain',1),('position_d_gain',2)):o+=[f'<{k}>{g[i]:.5f}</{k}>' for g in G]
    o+=[f'<position_cmd_min>{-g[3]:g}</position_cmd_min>' for g in G]+[f'<position_cmd_max>{g[3]:g}</position_cmd_max>' for g in G];return '\n      '.join(o)+'\n    </plugin>',J
def cena(J):                                                           # mesmos tempos e angulos da cena "Segurar a lata"; so faltam 1,9 s, a chegada da lata
    R={}
    for s in PAS:a=v1(s['t'])-1.9;R.setdefault(s['drive'],[]).append((a,a+v1(s['for']),np.radians(v1(s['to']))))
    ts=sorted({round(x,2) for L in R.values() for a,b,_ in L for x in np.arange(a,b+.01,.02)});o=[f'joint_names: "{j["n"]}"' for j in J]
    def ang(d,t):
        v=0.
        for a,b,x in sorted(R[d]):k=np.clip((t-a)/(b-a),0,1);v+=(x-v)*k*k*(3-2*k)
        return v
    for t in ts:o.append('points { '+' '.join(f'positions: {ang(j["mim"] or j["n"],t)*(j["raz"] if j["mim"] else 1):.4f}' for j in J)+f' time_from_start {{ sec: {int(t)} nsec: {round((t-int(t))*1e9)} }} }}')
    return '\n'.join(o)+'\n'
for comp in(True,False):
    n=NOME+('' if comp else '_leve');E=[e for e in MAS if comp or e in RIG];pl,J=controle(comp)
    x=[f'<?xml version="1.0"?>\n<sdf version="1.11">\n  <model name="mao">',f'<!-- gerado por scripts/gera_sdf.py; nao editar. Massa {TOTAL*1e3:.1f} g. Eixos: +Z ponta dos dedos, -Y dorso, +Y palma, -X polegar. -->','<self_collide>false</self_collide>',
       '<!-- tire esta junta para prender a mao num braco --><joint name="mundo_base" type="fixed"><parent>world</parent><child>base</child></joint>',*(elo(e,comp) for e in E),*(junta(j,comp) for j in JU if j['t']=='revolute' and j['fi'][0] in E),pl]
    (MO/n/'model.sdf').write_text('\n    '.join(x)+'\n  </model>\n</sdf>\n',encoding='utf8',newline='\n');(MO/n/'cena_lata.txt').write_text(cena(J),newline='\n')
    (MO/n/'model.config').write_text(f'<?xml version="1.0"?>\n<model>\n  <name>{n}</name>\n  <version>1.0</version>\n  <sdf version="1.11">model.sdf</sdf>\n  <description>Mao COVVI com capa, luva, central K8 e dedos tateis{"" if comp else "; so os 12 elos rigidos"}</description>\n</model>\n',encoding='utf8',newline='\n')
    eng='<engine><filename>gz-physics-bullet-featherstone-plugin</filename></engine>' if comp else '';cil=lambda r,h:f'<geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>';I=.27*(3*.0265**2+.134**2)/12
    (RAIZ/f'mundo{"" if comp else "_leve"}.sdf').write_text(f'''<?xml version="1.0"?>
<sdf version="1.11">
  <world name="mao">
    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics">{eng}</plugin>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <light name="sol" type="directional"><cast_shadows>true</cast_shadows><pose>0 0 2 0 0 0</pose><diffuse>0.9 0.9 0.9 1</diffuse><specular>0.3 0.3 0.3 1</specular><direction>-0.4 0.3 -0.9</direction></light>
    <model name="chao"><static>true</static><link name="l"><collision name="c"><geometry><plane><normal>0 0 1</normal><size>2 2</size></plane></geometry></collision><visual name="v"><geometry><plane><normal>0 0 1</normal><size>2 2</size></plane></geometry><material><ambient>.8 .8 .8 1</ambient><diffuse>.8 .8 .8 1</diffuse></material></visual></link></model>
    <!-- mao deitada, eixo a 80 mm do chao, dedos para +X -->
    <include><uri>model://{n}</uri><pose>0 0 0.08 0 1.5707963 0</pose></include>
    <!-- lata de 53 x 134 mm, 270 g, ja na posicao de pega; o apoio de 13 mm sai depois que a mao fecha -->
    <model name="apoio"><static>true</static><pose>0.089 0.034 0.0065 0 0 0</pose><link name="l"><collision name="c">{cil(.015,.013)}</collision><visual name="v">{cil(.015,.013)}</visual></link></model>
    <model name="lata"><pose>0.089 0.034 0.08 0 0 0</pose><link name="l"><inertial><mass>0.27</mass><inertia><ixx>{I:.4g}</ixx><iyy>{I:.4g}</iyy><izz>{.27*.0265**2/2:.4g}</izz></inertia></inertial><collision name="c">{cil(.0265,.134)}<surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode><bullet><friction>0.9</friction></bullet></friction></surface></collision><visual name="v">{cil(.0265,.134)}<material><ambient>.75 .76 .78 1</ambient><diffuse>.75 .76 .78 1</diffuse><specular>.6 .6 .6 1</specular></material></visual></link></model>
  </world>
</sdf>
''',encoding='utf8',newline='\n')
if __name__=='__main__':
    print('pecas',len(USO),'elos',len(MAS),'juntas',len(MOV),'massa %.1f g'%(TOTAL*1e3));print({e:round(m*1e3,2) for e,(m,_,_) in MAS.items() if e in RIG})
    s=[(e,m*1e3) for e,(m,_,_) in MAS.items() if e not in RIG];print('seguidores: massa g min %.4f max %.3f'%(min(x[1] for x in s),max(x[1] for x in s)),'inercia refletida',{j['n']:'%.2e'%refletida(j['n']) for j in MOT})
