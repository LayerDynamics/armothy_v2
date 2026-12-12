% Differential transition coupons. Run inside a new external results directory.
% Arguments are the hand_extract JSON, patch name without slash and mesh in um.
args=argv();
addpath([getenv('HOME') '/opt/openEMS/share/openEMS/matlab'])
addpath([getenv('HOME') '/opt/openEMS/share/CSXCAD/matlab'])
data=jsondecode(fileread(args{1}));
key=args{2}; h=str2double(args{3})/1000;
assert(h>=.02 && h<=.1)
pair=['/' key(1:end-2)];
vias={};
for i=1:numel(data.geom)
    v=data.geom{i};
    if strcmp(v{1},'via')
        vias{end+1}=v;
    end
end
points=@(net) cell2mat(cellfun(@(v) v{5}(:),vias(cellfun(@(v) strcmp(v{2},net),vias)),'UniformOutput',false));
pos=sortrows(points([pair '_P'])',1);
neg=points([pair '_N'])';
a=pos(str2double(key(end))+1,:);
[~,m]=min(sum((neg-a).^2,2)); b=neg(m,:);
axis1=(b-a)/norm(b-a);
rot=[axis1; -axis1(2) axis1(1)];
center=(a+b)/2; half=norm(b-a)/2;
usb=strcmp(pair,'/USB_D'); R=100-10*usb; radius=.2+.06*usb;
z=[0 .1415 .2867 1.2347 1.3799 1.5214];
dest=3+strcmp(pair,'/CSI_D0')+3*usb;
fprintf('%s %s pitch %.5f exit %.5f\n',data.sha,key,2*half,z(dest))
FDTD=InitFDTD('TimeStepFactor',.85,'NrTS',15000,'EndCriteria',1e-5);
FDTD=SetGaussExcite(FDTD,0,20e9);
FDTD=SetBoundaryCond(FDTD,{'PML_4','PML_4','PML_4','PML_4','PML_4','PML_4'});
CSX=InitCSX();
n=round(2.1/h);
mesh.x=(-n:n)*h; mesh.y=mesh.x; mesh.z=[];
for i=1:5
    mesh.z=[mesh.z linspace(z(i),z(i+1),1+round((z(i+1)-z(i))/h))];
end
mesh.z=unique([-8*h:h:-h mesh.z z(end)+(1:8)*h]);
CSX=DefineRectGrid(CSX,1e-3,mesh);
CSX=AddMaterial(CSX,'fr4');
CSX=SetMaterialProperty(CSX,'fr4','Epsilon',4.4);
CSX=AddBox(CSX,'fr4',1,[-3 -3 0],[3 3 z(end)]);
CSX=AddMetal(CSX,'cu');
for plane=z([2 5])
    CSX=AddBox(CSX,'cu',3,[-3 -3 plane],[3 3 plane]);
    for x=[-half half]
        CSX=AddCylinder(CSX,'fr4',4,[x 0 plane-.02],[x 0 plane+.02],radius+.15);
    end
end
grounds=rot*(points('/GND')-center');
for pt=grounds
    if max(abs(pt))<1.6
        CSX=AddCylinder(CSX,'cu',5,[pt' 0],[pt' z(end)],.12);
    end
end
for x=[-half half]
    CSX=AddCylinder(CSX,'cu',6,[x 0 0],[x 0 z(end)],.12);
    for zi=z
        CSX=AddCylinder(CSX,'cu',7,[x 0 zi-.01],[x 0 zi+.01],radius);
    end
end
edge=ceil((half-radius)/h)*h;
[CSX,p1]=AddLumpedPort(CSX,10,1,R,[-edge 0 0],[edge 0 0],[1 0 0],true);
[CSX,p2]=AddLumpedPort(CSX,10,2,R,[-edge 0 z(dest)],[edge 0 z(dest)],[1 0 0],false);
WriteOpenEMS('pair.xml',FDTD,CSX)
assert(system('openEMS pair.xml --numThreads=2 >solver.log 2>&1')==0)
freq=[.24 .5 1 2 4]*1e9;
p1=calcPort(p1,'.',freq); p2=calcPort(p2,'.',freq);
s11=p1.uf.ref./p1.uf.inc;
s21=p2.uf.ref./p1.uf.inc;
assert(all(isfinite(s11)) && all(isfinite(s21)) && max(abs(s21))>0)
disp('GHz S11_dB S21_dB sum_power')
disp([freq(:)/1e9 20*log10(abs(s11(:))) 20*log10(abs(s21(:))) abs(s11(:)).^2+abs(s21(:)).^2])
% Numerical sanity only. Do not accept divergent runs or infer a channel pass.
logtext=lower(fileread('solver.log'));
assert(isempty(strfind(logtext,'warning')) && isempty(strfind(logtext,'error:')))
assert(max(abs(s11).^2+abs(s21).^2)<1.01)
