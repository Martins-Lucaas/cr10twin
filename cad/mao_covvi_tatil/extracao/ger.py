"""Lê os Gerbers dos nós e da central (pasta Altium da tese)."""
import sys,zipfile,shapely,numpy as np
from pathlib import Path
RAIZ=Path(__file__).resolve().parent.parent;ENT,SAI=RAIZ/"entradas",RAIZ/"saida";SAI.mkdir(exist_ok=True);T=str(RAIZ.parents[1]);sys.path.append(T+"/ferramentas");sys.dont_write_bytecode=True
import gerb
def camada(z,nome,e):
    g=shapely.Polygon()
    L=gerb.le(z.read(nome+'.'+e).decode('latin1'))
    if all(x[0] for x in L):return shapely.union_all([x[1] for x in L])
    for x in L:g=g.union(x[1]) if x[0] else g.difference(x[1])
    return g
def dedo(f):return zipfile.ZipFile(T+f"/No_Tatil_2/Fabricacao_dedos/Dedo_{f}_Gerber_NC.zip"),'Dedo_'+f
