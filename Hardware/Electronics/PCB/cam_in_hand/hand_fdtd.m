% Differential transition coupons. Run inside a new external results directory.
% Arguments are the hand_extract JSON, patch name without slash and mesh in um.
args=argv();
assert(numel(args)==3 || (numel(args)==4 && any(strcmp(args{4},{'filled','no_inner_lands'}))))
reverse=strcmp(getenv("HAND_PORT"),"2");
refined=numel(args)==4;
omit=refined && strcmp(args{4},'no_inner_lands');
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
FDTD=InitFDTD('TimeStepFactor',.85,'NrTS',30000,'EndCriteria',1e-5);
FDTD=SetGaussExcite(FDTD,0,20e9);
FDTD=SetBoundaryCond(FDTD,{'PML_4','PML_4','PML_4','PML_4','PML_4','PML_4'});
CSX=InitCSX();
n=round(2.1/h);
mesh.x=(-n:n)*h; mesh.y=mesh.x; mesh.z=[];
if refined
    patch=data.patches.(['x_' key]);
    assert(norm(patch.center(:)-center')<1e-6)
    % Pin both port edges to the physical lands on every grid.
    edge=half-radius;
    knots=[0 edge half-.12 half+.12 half+radius half+radius+.15 1.05];
    px=[];
    for i=1:numel(knots)-1
        px=[px linspace(knots(i),knots(i+1),max(2,1+round(diff(knots(i:i+1))/h)))];
    end
    tail=linspace(1.05,2.1,1+round(1.05/min(.075,1.5*h)));
    mesh.x=unique([px -px tail -tail]);
    mesh.y=unique([linspace(-1.05,1.05,1+2*round(1.05/h)) tail -tail]);
end
for i=1:5
    mesh.z=[mesh.z linspace(z(i),z(i+1),1+round((z(i+1)-z(i))/h))];
end
mesh.z=unique([-8*h:h:-h mesh.z z(end)+(1:8)*h]);
CSX=DefineRectGrid(CSX,1e-3,mesh);
CSX=AddMaterial(CSX,'fr4');
CSX=SetMaterialProperty(CSX,'fr4','Epsilon',4.4);
if ~refined
    CSX=AddBox(CSX,'fr4',1,[-3 -3 0],[3 3 z(end)]);
else
    CSX=AddMaterial(CSX,'bond');
    CSX=SetMaterialProperty(CSX,'bond','Epsilon',4.16);
    CSX=AddMaterial(CSX,'core');
    CSX=SetMaterialProperty(CSX,'core','Epsilon',4.6);
    CSX=AddBox(CSX,'bond',2,[-3 -3 0],[3 3 z(end)]);
    for bounds=[z(2) .4107 z(4);z(3) 1.1107 z(5)]
        CSX=AddBox(CSX,'core',3,[-3 -3 bounds(1)],[3 3 bounds(2)]);
    end
end
CSX=AddMetal(CSX,'cu');
for plane=z([2 5])
    CSX=AddBox(CSX,'cu',4,[-3 -3 plane],[3 3 plane]);
    if refined
        layer='In1';
        if plane==z(5), layer='In4'; end
        mask=char(patch.(layer));
        % Sample rotated board masks and remove voids in contiguous row spans.
        for j=2:numel(mesh.y)-1
            y=mesh.y(j);
            board=rot'*[mesh.x; y*ones(size(mesh.x))];
            ij=round(board/patch.pitch)+151;
            inside=all(ij>=1 & ij<=301);
            missing=false(size(mesh.x));
            missing(inside)=mask(sub2ind(size(mask),ij(1,inside),ij(2,inside)))=='0';
            run=diff([false missing false]);
            for span=[find(run==1);find(run==-1)-1]
                lo=mean(mesh.x(span(1)-1:span(1)));
                hi=mean(mesh.x(span(2):span(2)+1));
                CSX=AddBox(CSX,'fr4',5,[lo mean(mesh.y(j-1:j)) plane-.009], ...
                                       [hi mean(mesh.y(j:j+1)) plane+.009]);
            end
        end
    else
    for x=[-half half]
        CSX=AddCylinder(CSX,'fr4',5,[x 0 plane-.02],[x 0 plane+.02],radius+.15);
    end
    end
end
grounds=rot*(points('/GND')-center');
for pt=grounds
    if max(abs(pt))<1.6
        CSX=AddCylinder(CSX,'cu',6,[pt' 0],[pt' z(end)],.12);
    end
end
for x=[-half half]
    CSX=AddCylinder(CSX,'cu',6,[x 0 0],[x 0 z(end)],.12);
    lands=z;
    if omit
        % What-if only. Keep through barrel, BOTH outer lands and active breakout.
        lands=unique(z([1 dest end]));
    end
    for zi=lands
        CSX=AddCylinder(CSX,'cu',7,[x 0 zi-.01],[x 0 zi+.01],radius);
    end
end
if ~refined, edge=ceil((half-radius)/h)*h; end
[CSX,p1]=AddLumpedPort(CSX,10,1,R,[-edge 0 0],[edge 0 0],[1 0 0],~reverse);
[CSX,p2]=AddLumpedPort(CSX,10,2,R,[-edge 0 z(dest)],[edge 0 z(dest)],[1 0 0],reverse);
WriteOpenEMS('pair.xml',FDTD,CSX)
assert(system('openEMS pair.xml --numThreads=1 >solver.log 2>&1')==0)
freq=(1:400)*1e7;
if reverse
    tmp=p1; p1=p2; p2=tmp;
end
p1=calcPort(p1,'.',freq); p2=calcPort(p2,'.',freq);
s11=p1.uf.ref./p1.uf.inc;
s21=p2.uf.ref./p1.uf.inc;
assert(all(isfinite(s11)) && all(isfinite(s21)) && max(abs(s21))>0)
waves=[freq(:) real(s11(:)) imag(s11(:)) real(s21(:)) imag(s21(:))];
save('-ascii','waves.txt','waves')
disp('GHz S11_dB S21_dB sum_power')
disp([freq(:)/1e9 20*log10(abs(s11(:))) 20*log10(abs(s21(:))) abs(s11(:)).^2+abs(s21(:)).^2]([24 50 100 200 400],:))
% Numerical sanity only. Do not accept divergent runs or infer a channel pass.
logtext=lower(fileread('solver.log'));
assert(isempty(strfind(logtext,'warning')) && isempty(strfind(logtext,'error:')))
assert(max(abs(s11).^2+abs(s21).^2)<1.01)
