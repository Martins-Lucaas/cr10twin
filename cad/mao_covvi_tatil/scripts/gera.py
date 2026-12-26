"""Escreve o projeto 3D (Partdown) a partir de mao.pkl, ele.pkl e correntes.pkl. uso: gera.py <pasta project>"""
import sys,os,pickle,json,base64,struct,datetime
from cin import *;from base import ENT,SAI
OUT=sys.argv[1];H=np.array([[-1,0,0],[0,0,1],[0,1,0.]])                  # mao -> projeto: Z para cima (dedos), dorso na frente
MA=pickle.load(open(SAI/'mao.pkl','rb'));E=pickle.load(open(SAI/'ele.pkl','rb'));CO=pickle.load(open(ENT/'correntes.pkl','rb'))
DN=['indicador','medio','anelar','mindinho','polegar'];AC=dict(indicador='indicador',medio='médio',anelar='anelar',mindinho='mindinho',polegar='polegar')
V3=lambda v:'['+', '.join('0' if abs(x)<5e-5 else f'{x:.4f} mm' for x in v)+']'
D3=lambda v:'['+', '.join(f'{x:.6f}' for x in v)+']'
def stl(n,v,f):
    a=np.zeros(len(f),dtype=[('n','<f4',3),('v','<f4',(3,3)),('a','<u2')]);a['v']=np.asarray(v)[np.asarray(f)]
    open(f'{OUT}/{n}.stl.txt','w',newline='\n').write(base64.b64encode(bytes(80)+struct.pack('<I',len(f))+a.tobytes()).decode())
FR={}                                                                  # quadros extras por peca
def quadro_(p,nome,o_,z,x,loc=False):
    if not loc:o_,z,x=H@o_,H@z,H@x
    FR.setdefault(p,[]).append(f'  frame {nome} = place(origin: {V3(o_)}, z: {D3(z)}, x: {D3(x)})')
PT={}
def peca(n,t,mat,cor,v,f,com,loc=False,des='',feito='bought'):
    PT[n]=dict(t=t,mat=mat,cor=cor,com=com,des=des,feito=feito);stl(n,np.asarray(v) if loc else np.asarray(v)@H.T,f)
# ---------- mao ----------
BOR='"Silicone rubber over aluminium frame" (density: 1700 kg/m3)';PRE='"Silicone rubber" (density: 1150 kg/m3)';PLA='"Glass-filled nylon" (density: 1350 kg/m3)'
def titulo(n):
    p=n.split('_');d=AC.get(p[1] if p[0] in('anel','dobra','junta') else p[0],'')
    F=dict(base='Palma com a capa de borracha',polegar_base='Raiz do polegar com a capa',polegar_proximal='Polegar, primeiro segmento com a capa',polegar_distal='Polegar, ponta rígida',chapa='Proteção rígida do dorso',tela='Tela da prótese',tela_icones='Ícones da tela',botao='Botão de liga e desliga',parafusos='Parafusos da proteção',malha='Punho da luva protetora de malha',colar='Anel do punho',acoplamento='Acoplamento rápido do punho',esferas='Esferas do acoplamento',bossa_lateral='Base do botão lateral',botao_lateral='Botão lateral')
    if n in F:return F[n]
    if p[0]=='membrana':return f'Capa: dobra {int(p[1])+1} da membrana do polegar'
    if p[0]=='prega':return f'Capa: prega {int(p[1])+1} da raiz do polegar'
    if p[0]=='anel':return f'Capa: gomo {int(p[2])+1} do {d}'
    if p[0]=='dobra':return f'Capa: prega {int(p[2])+1} na base do {d}'
    if p[0]=='junta':return f'Articulação do {d}'
    return f'{d.capitalize()}, '+('primeiro segmento' if p[1]=='proximal' else 'ponta rígida')
def material(n):
    if n in('chapa','botao','botao_lateral','bossa_lateral') or n.endswith('distal') or n.startswith('junta'):return PLA
    if n in('colar','acoplamento'):return '"6061-T6"'
    if n in('esferas','parafusos'):return '"304 stainless"'
    if n in('tela','tela_icones'):return '"Glass" (density: 2500 kg/m3)'
    if n=='malha':return '"Knitted nylon" (density: 700 kg/m3)'
    return PRE if n.split('_')[0] in('membrana','prega','anel','dobra') else BOR
for n,(v,f) in MA.items():peca(n,titulo(n),material(n),cor(n),v,f,'Modelado a partir das fotos e da superfície da capa usada na tese.')
for n,p in E['P'].items():peca(n,p['t'],p['mat'],p['cor'],p['m'].vertices,p['m'].faces,'Malha gerada dos arquivos da placa e da rota das fitas do projeto.' if 'espuma' not in n else 'Silicone antichama, porque o EVA amolece e queima perto da placa quente. Sugestão de montagem: não está nos arquivos do projeto.',des=p['des'])
for n,(m,c,mt,t) in E['NOP'].items():peca(n,t,mt,c,m.vertices,m.faces,'Malha exata do arquivo da placa do dedo.',loc=True)
# ---------- juntas ----------
LK={'b':'base','r':'polegar_base','p':'polegar_proximal','d':'polegar_distal',**{f+e:g+'_'+e for f,g in G.items() for e in('proximal','distal')}}
DR={'index':'flexao_indicador','middle':'flexao_medio','ring':'flexao_anelar','little':'flexao_mindinho','flex':'flexao_polegar','op':'oposicao_polegar'};CH={'index':'indexproximal','middle':'middleproximal','ring':'ringproximal','little':'littleproximal','flex':'p','op':'r'}
TM={d:np.degrees(AX[l][2]) for d,l in CH.items()}                       # curso de cada motor, em graus
perp=lambda u:un(np.cross(u,[0,0,1.] if abs(u[2])<.8 else [1.,0,0]))
U_,J_,F_,X_=[],[],[],[];usa=lambda n,extra='':U_.append(f'  use {n} = part("{n}.part"{extra})')
usa('base')
for l in('r','p','d',*[f+e for f in G for e in('proximal','distal')]):
    A,U,mxa,d,pai=AX[l];n=LK[l];quadro_(LK[pai],'eixo_'+n,A,U,perp(U));quadro_(n,'eixo',A,U,perp(U));usa(n);g=np.degrees(mxa)
    if CH[d]==l:J_.append(f'  joint {DR[d]} = revolute({LK[pai]}.eixo_{n}, {n}.eixo, same_way: true, limit: 0..{g:.2f} deg, at: 0 deg)')
    else:J_.append(f'  joint segue_{n} = revolute({LK[pai]}.eixo_{n}, {n}.eixo, same_way: true, follows: {DR[d]}, ratio: {g/TM[d]:.6f}, at: 0 deg)')
for n,(pai,l,x) in SEG.items():
    A,U,mxa,d,_=AX[l];quadro_(n,'eixo',A,U,perp(U));usa(n);J_.append(f'  joint segue_{n} = revolute({LK[pai]}.eixo_{LK[l]}, {n}.eixo, same_way: true, follows: {DR[d]}, ratio: {x*np.degrees(mxa)/TM[d]:.6f}, at: 0 deg)')
for n in PT:quadro_(n,'org',np.zeros(3),[0,0,1.],[1.,0,0],loc=True)
fx=lambda pai,n:F_.append(f'  joint fixa_{n} = fixed({pai}.org, {n}.org, same_way: true)')
for n in FIXAS:usa(n);fx('base',n)
for n,l in EL.items():
    if n.startswith('junta_'):usa(n);fx(LK[l],n)
for n,p in E['P'].items():usa(n);fx(p['elo'],n)
# ---------- nos: a mesma placa cinco vezes ----------
NMS=['Indicador','Medio','Anelar','Mindinho','Polegar']
for n in NMS:M=E['MN'][n];quadro_(E['LN'][n],'no',M[:3,3],M[:3,2],M[:3,0])
for g in E['NOP']:
    q=[n for n in NMS if (g!='no_cobre' or n!='Polegar') and (g!='no_cobre_polegar' or n=='Polegar')];usa(g,f', copies: {len(q)}' if len(q)>1 else '')
    for i,n in enumerate(q):F_.append(f'  joint fixa_{g}_{n.lower()} = fixed({E["LN"][n]}.no, {g}{f"[{i}]" if len(q)>1 else ""}.org, same_way: true)')
# ---------- lacos ----------
vis={}
for o_ in CO:
    d=o_['n'].lower();pai=LK[o_['l']];ch=LK[o_['ch']];k=('a' if 'distal' in ch else 'r' if (d,ch)==('polegar','polegar_base') else 'cauda' if o_['W']>3.3 else 'b');nm_=f'laco_{k}_{d}';o_['nome']=nm_;assert nm_ not in vis;vis[nm_]=1
    quadro_(pai,nm_,o_['P'],o_['U'],o_['t']);a,r=np.degrees(o_['a']),np.degrees(o_['r']);ant=f'{pai}.{nm_}';q=6 if k in('cauda',) else 10
    for i in range(len(a)):
        o_["fl"][i]=np.copysign(max(abs(o_["fl"][i]),.03),o_["fl"][i])
        s=f'{nm_}_{i}';U_.append(f'  use {s} = part("trecho.part", largura: {o_["W"]:.3f} mm, corda: {o_["ln"][i]:.4f} mm, flecha: {o_["fl"][i]:.4f} mm, desvio: {o_["dl"]:.4f} mm'+('' if q==10 else f', trilhas: {q}')+')')
        X_.append(f'  joint {s}_j = revolute({ant}, {s}.inicio, same_way: true, follows: {DR[o_["d"]]}, ratio: {(r[i]-(r[i-1] if i else 0))/TM[o_["d"]]:.6f}, at: {a[i]-(a[i-1] if i else 0):.4f} deg)');ant=s+'.fim'
open(f'{OUT}/trecho.part.txt','w',encoding='utf8',newline='\n').write('''partdown 3
part "PCB flexível, trecho que dobra" {
  bought
  designation ""
  material "Polyimide" (density: 1420 kg/m3)
  color "#b8781c"
  // rough: a PCB flexível real é uma folha contínua; aqui cada dobra é uma corrente de 12 trechos curvos.
  param largura = 3.1 mm in 1..10 mm "Largura"
  param corda = 4 mm in 0.5..12 mm "Comprimento do trecho"
  param flecha = 0.8 mm in -8..8 mm "Curvatura do trecho"
  param desvio = 0 mm in -2..2 mm "Desvio lateral"
  param trilhas: count = 10 in 1..20 "Trilhas de cobre"
  let passo = (largura - 0.5 mm) / (trilhas - 1)
  sketch linha on xy(-largura / 2) { eixo = stroke([0, 0], arc([corda, 0], through: [corda / 2, flecha]), width: 0.11 mm) }
  fita = extrude(linha, largura)
  // Condutores de cobre, visíveis sob a coverlay.
  sketch cobre on xy(0.25 mm - passo / 4 - largura / 2) { fio = stroke([0, 0], arc([corda, 0], through: [corda / 2, flecha]), width: 0.14 mm) }
  trilha = extrude(cobre, passo / 2)
  mais = repeat(trilha, count: trilhas, by: [0, 0, passo])
  color trilha.side(left[0]) "#e6b450"
  color trilha.side(right[0]) "#e6b450"
  color mais.side(left[0]) "#e6b450"
  color mais.side(right[0]) "#e6b450"
  frame inicio = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame fim = place(origin: [corda, 0, desvio], z: [0, 0, 1], x: [1, 0, 0])
}
''')
for n,p in PT.items():
    open(f'{OUT}/{n}.part.txt','w',encoding='utf8',newline='\n').write(f'partdown 3\npart "{p["t"]}" {{\n  {p["feito"]}\n  designation "{p["des"]}"\n  material {p["mat"]}\n  color "{p["cor"]}"\n  // {p["com"]}\n  malha = import("{n}.stl")\n'+'\n'.join(FR.get(n,[]))+'\n}\n')
def pose_(n,q):return f'  pose {n} = ['+', '.join(f'{DR[d]}: {q.get(d,0)*TM[d]:.1f} deg' for d in DR)+']'
PO=[pose_('aberta',{}),pose_('segurar',dict(index=.55,middle=.55,ring=.55,little=.55,flex=.35,op=.95)),pose_('fechada',dict(index=.75,middle=.75,ring=.75,little=.75,flex=.5,op=.95))]
open(OUT+'/main.asm.txt','w',encoding='utf8',newline='\n').write('partdown 3\nassembly "Mão protética com central e dedos táteis" {\n'+'\n'.join(U_)+'\n\n  // Um motor por dedo, mais a oposição do polegar; os outros segmentos e a capa seguem em proporção.\n'+'\n'.join(J_)+'\n\n  // O que anda junto com cada segmento.\n'+'\n'.join(F_)+'\n\n  // rough: cada laço livre da PCB flexível em 12 trechos, ajustados à rota calculada no projeto.\n'+'\n'.join(X_)+'\n\n'+'\n'.join(PO)+'\n}\n')
agora=datetime.datetime.now(datetime.timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')
if os.path.exists(OUT+'/design.json'):agora=json.load(open(OUT+'/design.json',encoding='utf8'))['createdOnFiles']['at']
json.dump({"v":1,"createdOnFiles":{"v":1,"at":agora},"title":"Mão protética com central e dedos táteis","units":"engineering","up":"z","couldInjure":True,"risks":[],"suggest":[{"title":"Try it","about":"Mão, sensores e central trabalhando"},{"title":"Build it","about":"Montar central, dedos e fitas na mão"}]},open(OUT+'/design.json','w',encoding='utf8'),ensure_ascii=False,indent=1)
json.dump({"views":[{"name":"Dorso","look":"front","explode":0},{"name":"Palma","look":"back","explode":0}]},open(OUT+'/saved-views.json','w',encoding='utf8'),ensure_ascii=False)
print('pecas',len(PT),'usos',len(U_),'juntas',len(J_)+len(F_)+len(X_),'bytes',sum(os.path.getsize(OUT+'/'+f) for f in os.listdir(OUT))//1000,'kB',TM)
