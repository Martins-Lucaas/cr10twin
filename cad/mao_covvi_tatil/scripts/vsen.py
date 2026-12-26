"""Folha sensora do Gerber (contorno pedido em 23/12) no referencial da fita: u ao longo, v atravessado."""
import pickle,shapely
from shapely.affinity import affine_transform as af
from base import ENT
D=pickle.load(open(ENT/'pecas.pkl','rb'))['D'];G=pickle.load(open(ENT/'gerbers.pkl','rb'))
def antigo(n,k):                                                       # centro da fita a 2,6 mm da borda, como no contorno novo
    b=D[n]['P0'].buffer(0).bounds;r=(b[2]-17,b[3]-35,b[2],b[3]) if k=='A' else (b[0],b[1],b[0]+17,b[1]+35);s=shapely.box(*r)
    if k=='A':return {e:af(g.intersection(s),[0,1,1,0,-r[1],-(r[2]-2.6)]) for e,g in G[n].items()}
    return {e:af(g.intersection(s),[0,-1,-1,0,r[3],(r[2]-2.6)]) for e,g in G[n].items()}
