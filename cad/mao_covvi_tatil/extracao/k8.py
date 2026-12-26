# camadas do gerber da central: une por blocos da mesma polaridade (rapido)
from ger import *;import glob,pickle,time,itertools
gerb.N=6
z=zipfile.ZipFile(glob.glob(T+'/PCB_Hand_Tactile_1/Fabricacao_K8/*.zip')[0]);b=[n for n in z.namelist() if n.upper().endswith('.GTO')][0][:-4];O={}
for e in('GTO','GBO','GTS','GBS','GTL'):
    t=time.time()
    try:L=gerb.le(z.read(b+'.'+e).decode('latin1'))
    except KeyError:print('sem',e);continue
    g=shapely.Polygon()
    for p,q in itertools.groupby(L,key=lambda x:x[0]):
        u=shapely.union_all([x[1] for x in q],grid_size=1e-4);g=shapely.union(g,u,grid_size=1e-4) if p else shapely.difference(g,u,grid_size=1e-4)
    O[e]=g;print(e,len(L),np.round(g.bounds,2),round(g.area,1),len(shapely.get_parts(g)),shapely.get_num_coordinates(g.simplify(.03)),'%.0fs'%(time.time()-t),flush=True)
    pickle.dump(O,open(SAI/'k8.pkl','wb'))
