"""Confere os modelos do Gazebo sem abrir o Gazebo: malhas, arvore de juntas, massas e a forma em tres poses contra o CAD.
uso: python3 conferir.py   (so precisa do numpy)"""
import json,sys,xml.etree.ElementTree as ET,numpy as np
from pathlib import Path
R=Path(__file__).resolve().parent;REF=json.loads((R/'referencia.json').read_text());ST=np.dtype([('n','<f4',3),('v','<f4',(3,3)),('a','<u2')])
F=lambda s:np.array([float(x) for x in s.split()])
SO_CENTRO,SO_CAIXA=slice(0,3),slice(3,9)                              # laco: o CAD junta fita e cobre numa peca so
CORPOS={'central_chips','central_ouro','central_pretos','central_metal','fita_mindinho_palma'}   # o CAD descarta faces repetidas destas, o que muda o centro de area mas nao a posicao
def rot(u,a):K=np.array([[0,-u[2],u[1]],[u[2],0,-u[0]],[-u[1],u[0],0]]);return np.eye(3)+np.sin(a)*K+(1-np.cos(a))*K@K
def mat(e):
    p=F(e.text) if e is not None and e.text else np.zeros(6);T=np.eye(4);T[:3,:3]=rot([0,0,1],p[5])@rot([0,1,0],p[4])@rot([1,0,0],p[3]);T[:3,3]=p[:3];return T
CH={}
def stl(uri):
    f=R/'modelo'/uri.removeprefix('model://')
    if f not in CH:CH[f]=np.frombuffer(f.read_bytes()[84:],ST)['v'].astype(float)
    return CH[f]
def resumo(t):a=np.linalg.norm(np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]),axis=1);return np.r_[(t.mean(1)*a[:,None]).sum(0)/a.sum(),t.min((0,1)),t.max((0,1))]
def confere(nome,completo):
    m=ET.parse(R/'modelo'/nome/'model.sdf').getroot().find('model');L={l.get('name'):l for l in m.findall('link')};J=[j for j in m.findall('joint') if j.get('type')=='revolute'];N={j.get('name') for j in J}
    pais={j.find('child').text:j for j in J};assert len(pais)==len(J) and set(pais)|{'base'}==set(L),'arvore de juntas'
    for j in J:
        g=j.find('axis/mimic');assert j.find('parent').text in L and abs(np.linalg.norm(F(j.find('axis/xyz').text))-1)<1e-6 and (g is None or g.get('joint') in N),j.get('name')
    M=0
    for n,l in L.items():
        i=l.find('inertial');M+=float(i.find('mass').text);k=lambda a:float(i.find('inertia/'+a).text);w=np.linalg.eigvalsh([[k('ixx'),k('ixy'),k('ixz')],[k('ixy'),k('iyy'),k('iyz')],[k('ixz'),k('iyz'),k('izz')]]);assert w[0]>0 and w[0]+w[1]>=w[2]*.999,('inercia',n)
        c={x.get('name') for x in l.findall('collision')};assert all(s.find('contact/collision').text in c for s in l.findall('sensor')),n
        for u in l.iter('uri'):assert len(stl(u.text)),u.text
    sen=[s.get('name') for l in L.values() for s in l.findall('sensor')];assert len(sen)==10,sen
    mot={j.get('name'):j for j in J};pior=[0,'',''];np_=0
    for pn,p in REF['poses'].items():
        T={'base':mat(L['base'].find('pose'))};q=lambda j:np.radians(REF['angulos'][pn].get(j,0))
        def onde(n):
            if n in T:return T[n]
            j=pais[n];g=j.find('axis/mimic');a=q(j.get('name')) if g is None else float(g.find('multiplier').text)*q(g.get('joint'))
            if g is None and j.get('name').startswith('segue_'):a=REF['razao'][j.get('name')][1]*q(REF['razao'][j.get('name')][0])
            pa=j.find('parent').text;C=mat(L[n].find('pose'));X=np.linalg.inv(mat(L[pa].find('pose')))@C@mat(ET.fromstring('<p>'+j.find('pose').text+'</p>'));G=np.eye(4);G[:3,:3]=rot(F(j.find('axis/xyz').text),a);T[n]=onde(pa)@X@G@np.linalg.inv(mat(ET.fromstring('<p>'+j.find('pose').text+'</p>')));return T[n]
        for n,l in L.items():
            for v in l.findall('visual'):
                k=v.get('name')
                if k.endswith('_cobre') and k.startswith('laco'):continue
                X=onde(n)@mat(v.find('pose'));t=stl(v.find('geometry/mesh/uri').text)@X[:3,:3].T+X[:3,3]*1e3;d=np.abs(resumo(t)-p[k])[SO_CENTRO if k.startswith('laco') else SO_CAIXA if k in CORPOS else slice(None)].max();np_+=1
                if d>pior[0]:pior=[d,k,pn]
    print(f'{nome}: {len(L)} elos, {len(J)} juntas, {len(sen)} sensores, {M*1e3:.1f} g, {np_} pecas x poses; maior desvio do CAD {pior[0]:.3f} mm ({pior[1]}, {pior[2]})');assert pior[0]<.05
    if completo:assert abs(M*1e3-REF['massa_g'])<3,M
confere('mao_covvi_tatil',True);confere('mao_covvi_tatil_leve',False)
x=[l.split(',') for l in (R/'taxels.csv').read_text().split()[1:]];assert len(x)==250 and all(abs(np.linalg.norm([float(v) for v in l[7:]])-1)<1e-3 for l in x);
b=[c for c in ET.parse(R/'modelo/mao_covvi_tatil/model.sdf').getroot().iter('collision') if (c.get('name') or '').startswith('col_palma')]
for l in x:                                                            # taxel dentro de caixa da palma nunca sentiria contato
    if l[1]=='base':P=np.array([float(v) for v in l[4:7]])/1e3;assert not any((np.abs(P-F(c.find('pose').text)[:3])<F(c.find('geometry/box/size').text)/2).all() for c in b),('taxel encoberto',l[:4])
print('taxels: 250 em',len({l[0] for l in x}),'sensores')
print('TUDO CERTO')
