% Lossless parallel plates. Uniform electric field along x, propagation along z.
args=argv();
addpath([getenv('HOME') '/opt/openEMS/share/openEMS/matlab'])
addpath([getenv('HOME') '/opt/openEMS/share/CSXCAD/matlab'])
h=str2double(args{1})/1000;
drive=str2double(args{2});
if numel(args)==2
    width=1; len=6; stub=.3; label='TEM';
else
    assert(numel(args)==3 && strcmp(args{3},'holdout'))
    width=.8; len=4; stub=.5; label='TEM-holdout';
end
assert(any(h==[.05 .025 .0125]) && any(drive==[1 2]))
FDTD=InitFDTD('TimeStepFactor',.85,'NrTS',120000,'EndCriteria',1e-9);
FDTD=SetGaussExcite(FDTD,0,20e9);
FDTD=SetBoundaryCond(FDTD,{'PEC','PEC','PMC','PMC','PMC','PMC'});
CSX=InitCSX();
mesh.x=0:h:.6;
mesh.y=0:h:width;
mesh.z=(-round(stub/h):round((len+stub)/h))*h;
CSX=DefineRectGrid(CSX,1e-3,mesh);
CSX=AddMaterial(CSX,'dielectric');
CSX=SetMaterialProperty(CSX,'dielectric','Epsilon',4.5);
CSX=AddBox(CSX,'dielectric',1,[-1 -1 -1],[2 2 7]);
[CSX,p1]=AddLumpedPort(CSX,10,1,100,[0 0 0],[.6 width 0],[1 0 0],drive==1);
[CSX,p2]=AddLumpedPort(CSX,10,2,100,[0 0 len],[.6 width len],[1 0 0],drive==2);
WriteOpenEMS('line.xml',FDTD,CSX)
assert(system('openEMS line.xml --numThreads=1 >solver.log 2>&1')==0)
freq=(1:400)*1e7;
p1=calcPort(p1,'.',freq); p2=calcPort(p2,'.',freq);
if drive==2
    tmp=p1; p1=p2; p2=tmp;
end
s11=p1.uf.ref./p1.uf.inc;
s21=p2.uf.ref./p1.uf.inc;
spectra=[freq(:) real(s11(:)) imag(s11(:)) real(s21(:)) imag(s21(:))];
save('-ascii','waves.txt','spectra')
assert(all(isfinite(spectra(:))))
fprintf('%s %g %g complete\n',label,h*1000,drive)
