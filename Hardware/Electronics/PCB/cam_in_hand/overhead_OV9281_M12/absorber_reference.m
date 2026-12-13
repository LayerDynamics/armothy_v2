% Normal-incidence TEM boundary control independent of the via launch.
args=argv();
assert(numel(args)==2 || (numel(args)==3 && strcmp(args{3},'narrow')))
height=.6; width=1; label='TEM';
if numel(args)==3
    height=.15; width=.3; label='TEM-narrow';
end
addpath([getenv('HOME') '/opt/openEMS/share/openEMS/matlab'])
addpath([getenv('HOME') '/opt/openEMS/share/CSXCAD/matlab'])
step=str2double(args{1});
bc=args{2};
assert(any(step==[25 50]) && any(strcmp(bc,{'PML_4','PML_8','PMC','PEC','MUR','CUBIC_8'})))
h=step/1000;
cells=0;
if strncmp(bc,'PML_',4), cells=str2double(bc(5:end)); end
if strcmp(bc,'CUBIC_8'), cells=8; end
steps=60000;
if numel(args)==3
    steps=480000;
    if step==50, steps=2400000; end
end
FDTD=InitFDTD('TimeStepFactor',.85,'NrTS',steps,'EndCriteria',1e-12);
FDTD=SetGaussExcite(FDTD,0,20e9);
walls={'PEC','PEC','PMC','PMC','PMC',bc};
if strcmp(bc,'MUR')
    FDTD=SetBoundaryCond(FDTD,walls,'MUR_PhaseVelocity',299792458/sqrt(4.5));
elseif strcmp(bc,'CUBIC_8')
    walls{6}='PML_8';
    % Integrate sigma*Z twice over thickness W to target 1e-4 amplitude.
    FDTD=SetBoundaryCond(FDTD,walls,'PML_Grading','-2*log(1e-4)*pow(D/W,3)/(Z*W)');
else
    FDTD=SetBoundaryCond(FDTD,walls);
end
CSX=InitCSX();
mesh.x=0:h:height;
mesh.y=0:h:width;
% Keep the start of each absorber at 6 mm.
mesh.z=(-round(.3/h):round(6/h)+cells)*h;
CSX=DefineRectGrid(CSX,1e-3,mesh);
CSX=AddMaterial(CSX,'dielectric');
CSX=SetMaterialProperty(CSX,'dielectric','Epsilon',4.5);
CSX=AddBox(CSX,'dielectric',1,[-1 -1 -1],[2 2 7]);
[CSX,port]=AddLumpedPort(CSX,10,1,100,[0 0 0],[height width 0],[1 0 0],true);
for z=[1 3 5]
    name=sprintf('voltage%d',z);
    CSX=AddProbe(CSX,name,0);
    CSX=AddBox(CSX,name,20,[0 width/2 z],[height width/2 z]);
end
WriteOpenEMS('control.xml',FDTD,CSX)
assert(system('openEMS control.xml --numThreads=1 >solver.log 2>&1')==0)
fprintf('%s boundary %s %g complete\n',label,bc,step)
