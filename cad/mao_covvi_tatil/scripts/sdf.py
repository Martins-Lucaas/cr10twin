"""Campo de distância da luva COVVI (referencial da mão, mm). phi<0 dentro."""
import numpy as np,trimesh,vtk,os,sys
from vtk.util.numpy_support import numpy_to_vtk,vtk_to_numpy,numpy_to_vtkIdTypeArray
from scipy.spatial import cKDTree
from scipy import ndimage as nd
from base import ENT,SAI
H=.5;LO=np.array([-52.,-26.,-44.]);HI=np.array([126.,176.,38.]);NG=(np.round((HI-LO)/H).astype(int)+1)
def eixos():return [LO[i]+H*np.arange(NG[i],dtype=np.float32) for i in range(3)]
def poly(V,F):
    p=vtk.vtkPolyData();q=vtk.vtkPoints();q.SetData(numpy_to_vtk(np.asarray(V,float),deep=1));p.SetPoints(q);c=vtk.vtkCellArray();f=np.c_[np.full(len(F),3),F].astype(np.int64).ravel();c.SetCells(len(F),numpy_to_vtkIdTypeArray(f,deep=1));p.SetPolys(c);return p
def dentro(m):
    s=vtk.vtkPolyDataToImageStencil();s.SetInputData(poly(m.vertices,m.faces));s.SetOutputOrigin(*LO);s.SetOutputSpacing(H,H,H);s.SetOutputWholeExtent(0,NG[0]-1,0,NG[1]-1,0,NG[2]-1)
    w=vtk.vtkImageStencilToImage();w.SetInputConnection(s.GetOutputPort());w.SetInsideValue(1);w.SetOutsideValue(0);w.SetOutputScalarTypeToUnsignedChar();w.Update();return vtk_to_numpy(w.GetOutput().GetPointData().GetScalars()).reshape(NG[2],NG[1],NG[0]).transpose(2,1,0)>0
def campo(m,banda=4.):
    I=dentro(m);d=np.where(I,-nd.distance_transform_edt(I),nd.distance_transform_edt(~I))*H;d=(d-np.sign(d)*H/2).astype(np.float32)
    P,fi=trimesh.sample.sample_surface_even(m,900000,seed=1);n=m.face_normals[fi];T=cKDTree(P);i=np.argwhere(np.abs(d)<banda);X=LO+i*H;r,k=T.query(X,k=4,workers=-1)
    s=((X[:,None]-P[k])*n[k]).sum(2);w=1/(r**2+.05);v=(s*w).sum(1)/w.sum(1);d[tuple(i.T)]=np.where(r[:,0]>1.,np.sign(d[tuple(i.T)])*r[:,0],v);return d
if __name__=='__main__':
    m=trimesh.load(ENT/'capa_luva.stl');d=campo(m);np.save(SAI/'capa.npy',d)
    from scipy.interpolate import RegularGridInterpolator as RI
    print('erro nos vertices',np.abs(RI(eixos(),d)(m.vertices[::50])).max(),'mm')
