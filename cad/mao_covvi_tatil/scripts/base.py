"""Pastas do pacote e leitura das juntas e das malhas das placas (extraídas de ../../Mao_Tatil_3D.html)."""
import gzip,json
from pathlib import Path
RAIZ=Path(__file__).resolve().parent.parent;ENT=RAIZ/'entradas';SAI=RAIZ/'saida';SAI.mkdir(exist_ok=True)
def carrega():
    with gzip.open(ENT/'projeto3d.json.gz','rt',encoding='utf8') as f:return json.load(f)
