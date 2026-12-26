"""Juntas da COVVI, posição das placas e malhas coloridas, do modelo 3D do projeto (18 MB, fora do git). saida: saida/projeto3d.json.gz"""
import gzip,json;from ger import RAIZ,SAI
l=[x for x in open(RAIZ.parent/'Mao_Tatil_3D.html',encoding='utf8').read().split('\n') if x.startswith('const [objects')][0];o,fl,ax,no,pa,po=json.JSONDecoder().raw_decode(l[l.index('=[[[')+1:])[0]
with open(SAI/'projeto3d.json.gz','wb') as f,gzip.GzipFile(fileobj=f,mode='wb',mtime=0) as g:g.write(json.dumps([[],[],ax,no,pa,[]],separators=(',',':')).encode())
