"""Camadas dos cinco nós e prova de que o nó é igual em todos. saida: gerbers.pkl"""
# o no e igual nos cinco dedos? (cobre, serigrafia, mascara dentro da caixa do no)
from ger import *;import pickle
N=shapely.box(23.8,57.2,40.4,81.2);O={}
for f in('Medio','Indicador','Anelar','Mindinho','Polegar'):
    z,n=dedo(f);O[f]={e:camada(z,n,e) for e in('GTL','GBL','GTO','GTS','GBS','GM2')}
    print(f,{e:round(O[f][e].intersection(N).symmetric_difference(O['Medio'][e].intersection(N)).area,3) for e in('GTL','GBL','GTO','GTS','GBS')},{e:np.round(O[f][e].bounds,1).tolist() for e in('GTL','GM2')})
pickle.dump(O,open(SAI/'gerbers.pkl','wb'))
