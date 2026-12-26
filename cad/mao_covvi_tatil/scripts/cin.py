"""Cinemática: matriz 4x4 de cada peça da mão para uma pose (fracao 0..1 por motor)."""
from juntas import *
from scipy.spatial.transform import Rotation as Ro
G={'index':'indicador','middle':'medio','ring':'anelar','little':'mindinho'}
EL={'base':'b','polegar_base':'r','polegar_proximal':'p','polegar_distal':'d',**{g+'_'+e:f+e for f,g in G.items() for e in('proximal','distal')},'junta_polegar':'p',**{'junta_'+g:f+'proximal' for f,g in G.items()}}
NP,NM,NW,NV=4,4,4,6
def giro(l,x):
    A,U,mxa,d,p=AX[l];R=Ro.from_rotvec(U*mxa*x).as_matrix();M=np.eye(4);M[:3,:3]=R;M[:3,3]=A-R@A;return M
FIXAS=['chapa','tela','tela_icones','botao','parafusos','malha','colar','acoplamento','esferas','bossa_lateral','botao_lateral']
SEG={}                                                                 # peca -> (elo pai, elo cuja junta segue, fracao)
for k in range(NV):SEG[f'membrana_{k}']=('b','r',1-(k+.5)/NV)
for k in range(NW):SEG[f'prega_{k}']=('r','p',1-(k+.5)/NW)
for k in range(NP):SEG[f'anel_polegar_{k}']=('p','d',(k+.5)/NP)
for f,g in G.items():
    for k in range(NP):SEG[f'anel_{g}_{k}']=(f+'proximal',f+'distal',(k+.5)/NP)
    for k in range(NM):SEG[f'dobra_{g}_{k}']=('b',f+'proximal',(k+.5)/NM)
def pose(q):
    B={'b':np.eye(4)}
    for l in('r','p','d',*[f+e for f in G for e in('proximal','distal')]):B[l]=B[AX[l][4]]@giro(l,q.get(AX[l][3],0))
    M={n:B[l] for n,l in EL.items()}
    for n in FIXAS:M[n]=np.eye(4)
    for n,(a,l,x) in SEG.items():M[n]=B[a]@giro(l,x*q.get(AX[l][3],0))
    return M,B
CORES=dict(base='#2a2b2d',polegar_base='#2a2b2d',polegar_proximal='#2a2b2d',chapa='#3b3b3a',tela='#07080a',tela_icones='#d5dbe2',botao='#29292a',parafusos='#141414',malha='#17181a',colar='#1b1c1e',acoplamento='#4a4b4d',esferas='#d4d6d8',bossa_lateral='#1f2022',botao_lateral='#2f3033')
def cor(n):return CORES.get(n) or ('#3b3b3a' if n.endswith(('distal','proximal')) else '#2f3031' if n.startswith('junta') else '#1e1f21')
FE={'index':.75,'middle':.75,'ring':.75,'little':.75,'flex':.6,'op':.95}
