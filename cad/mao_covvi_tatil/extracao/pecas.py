"""Rota das fitas, quadros dos nós e contornos, da fonte do teste de papel. uso: pecas.py ../../../Teste_papel/fonte ../saida/pecas.pkl"""
import sys,pickle;sys.path.insert(0,sys.argv[1]);sys.dont_write_bytecode=True
from render import *
if __name__=='__main__':
    C=colas();D=lp('monta2.pkl');R={n:pecas3d(n,C,D) for n in N_}
    obj=[(g,k,V,F) for g,k,V,F in OBJ if k=='sensor']
    pickle.dump(dict(R=R,obj=obj,rows=rows,MB=MB_,D={n:{k:v for k,v in d.items()} for n,d in D.items()}),open(sys.argv[2],'wb'))
    for n in N_:print(n,[(t,len(c),c[0].round(1).tolist(),c[-1].round(1).tolist()) for t,c,w,N in R[n]])
    import collections;print(collections.Counter((g,k) for g,k,_,_ in obj));print(np.array(MB_).round(3));print([(r[0],np.array(r[1]).round(2).tolist()) for r in rows])
