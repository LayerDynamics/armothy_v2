% OH3 isolated differential via coupons. See README for limits.
args=argv();
assert(numel(args)==3)
reverse=strcmp(getenv("OH3_PORT"),"2");
addpath([getenv('HOME') '/opt/openEMS/share/openEMS/matlab'])
addpath([getenv('HOME') '/opt/openEMS/share/CSXCAD/matlab'])
data=jsondecode(fileread(args{1}));
assert(any(strcmp(data.sha,{'d799bf4e64b1187102a91511c3c0c3e4d59df14277fa4c668979e70e52800a31','2024d88553faed7ae1ce08549fb9d26ba73d2cb912ad45d5d4a523f3191ac8c0','a185e4dbf86205be7a4f3a384e80c68065fd39eb34621167183bd6d59b51aa36'})))
trial=str2double(getenv('OH3_STITCH'));
assert(any(trial==[0 1]) && data.stitch==trial)
key=args{2}; h=str2double(args{3})/1000;
assert(h>=.025 && h<=.06)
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
R=100; radius=.2;
% Center planes, from 35/15.2 um Cu and 99.4/550/108.8/550/99.4 um gaps.
z=[0 .1245 .6897 .8137 1.3789 1.5034]; dest=4;
fprintf('%s %s pitch %.5f exit %.5f\n',data.sha,key,2*half,z(dest))
fprintf('OH3 ground lands 0.400 mm all six layers, native fill, variant=%d\n',trial)
FDTD=InitFDTD('TimeStepFactor',.85,'NrTS',30000,'EndCriteria',1e-5);
pulse=getenv('OH3_PULSE');
assert(any(strcmp(pulse,{'','balanced'})))
if strcmp(pulse,'balanced')
    % Two opposite Gaussian lobes, sigma=20 ps, separation=100 ps.
    % The first non-DC spectral null is at 10 GHz, above our 4 GHz band.
    disp('DIAGNOSTIC balanced pulse')
    FDTD=SetCustomExcite(FDTD,40e9, ...
        'exp(-0.5*((t-1.6e-10)/2e-11)^2)-exp(-0.5*((t-2.6e-10)/2e-11)^2)');
else
    FDTD=SetGaussExcite(FDTD,0,20e9);
end
side='PML_4';
if strcmp(getenv('OH3_SIDE'),'MUR'), side='MUR'; end
FDTD=SetBoundaryCond(FDTD,{side,side,side,side,'PML_4','PML_4'});
CSX=InitCSX();
mesh.z=[];
    patch=data.patches.(['x_' key]);
    assert(norm(patch.center(:)-center')<1e-6)
    % Pin both port edges to the physical lands on every grid.
    edge=half-radius;
    mid=max(1.05,half+radius+.25);
    outer=2.99/sum(abs(axis1));
    knots=[0 edge half-.12 half+.12 half+radius half+radius+.15 mid];
    px=[];
    for i=1:numel(knots)-1
        px=[px linspace(knots(i),knots(i+1),max(2,1+round(diff(knots(i:i+1))/h)))];
    end
    tail=linspace(mid,outer,1+round((outer-mid)/min(.075,1.5*h)));
    mesh.x=unique([px -px tail -tail]);
    mesh.y=unique([linspace(-mid,mid,1+2*round(mid/h)) tail -tail]);
% Add a uniform continuation outside the measured patch. Clamp masks only
% there so no new plane edge terminates inside the lateral absorbers.
    extra=0;
    if ~isempty(getenv('OH3_EXTRA_CELLS'))
        extra=str2double(getenv('OH3_EXTRA_CELLS'));
        assert(any(extra==[0 6 12]) && strcmp(pulse,'balanced'))
        fprintf('DIAGNOSTIC lateral extension %d cells per wall\n',extra)
    end
    reach=outer+(1:(6+extra))*(tail(end)-tail(end-1));
    mesh.x=[-fliplr(reach) mesh.x reach];
    mesh.y=[-fliplr(reach) mesh.y reach];
for i=1:5
    mesh.z=[mesh.z linspace(z(i),z(i+1),1+round((z(i+1)-z(i))/h))];
end
mesh.z=unique([-8*h:h:-h mesh.z z(end)+(1:8)*h]);
CSX=DefineRectGrid(CSX,1e-3,mesh);
CSX=AddMaterial(CSX,'fr4');
dk=str2double(getenv('OH3_DK'));
if isnan(dk), dk=4.5; end
assert(dk>3 && dk<6)
fprintf('cell-centered side=%s mesh_um=%g stitch=%s port=%s dk=%g\n',side,h*1000,getenv('OH3_STITCH'),getenv('OH3_PORT'),dk)
CSX=SetMaterialProperty(CSX,'fr4','Epsilon',dk);
CSX=AddBox(CSX,'fr4',1,[mesh.x(1) mesh.y(1) 0],[mesh.x(end) mesh.y(end) z(end)]);
CSX=AddMetal(CSX,'cu');
for i=[2 3 5]
    plane=z(i);
    layer=sprintf('In%d',i-1);
    mask=char(patch.(layer));
    % One cell per minimum box. Sampling at vertices with half-cell
    % boundaries produced boxes that contained no usable Yee edge.
    xc=(mesh.x(1:end-1)+mesh.x(2:end))/2;
    yc=(mesh.y(1:end-1)+mesh.y(2:end))/2;
    for j=1:numel(yc)
        local=[xc; yc(j)*ones(size(xc))];
        board=rot'*min(outer,max(-outer,local));
        ij=round(board/patch.pitch)+301;
        present=mask(sub2ind(size(mask),ij(1,:),ij(2,:)))=='1';
        run=diff([false present false]);
        for span=[find(run==1);find(run==-1)]
            CSX=AddBox(CSX,'cu',4,[mesh.x(span(1)) mesh.y(j) plane], ...
                [mesh.x(span(2)) mesh.y(j+1) plane]);
        end
    end
end
grounds=rot*(points('/GND')-center');
candidate=rot*([156.5;96.014]-center');
assert(sum(vecnorm(grounds-candidate)<1e-6)==trial)
if trial
    assert(max(abs(candidate))<outer-.48)
end
for pt=grounds
    if max(abs(pt))<outer-.48
        fprintf('Ground at %.4f %.4f mm relative to port center\n',pt(1),pt(2))
        assert(abs(pt(2))>.15 || abs(pt(1))>edge+.15)
        CSX=AddCylinder(CSX,'cu',6,[pt' 0],[pt' z(end)],.12);
        for zi=z
            CSX=AddCylinder(CSX,'cu',7,[pt' zi-.01],[pt' zi+.01],radius);
        end
    end
end
for x=[-half half]
    CSX=AddCylinder(CSX,'cu',6,[x 0 0],[x 0 z(end)],.12);
    lands=z;
    for zi=lands
        CSX=AddCylinder(CSX,'cu',7,[x 0 zi-.01],[x 0 zi+.01],radius);
    end
end

[CSX,p1]=AddLumpedPort(CSX,10,1,R,[-edge 0 0],[edge 0 0],[1 0 0],~reverse);
[CSX,p2]=AddLumpedPort(CSX,10,2,R,[-edge 0 z(dest)],[edge 0 z(dest)],[1 0 0],reverse);
if strcmp(getenv('OH3_TAPS'),'1')
    assert(strcmp(pulse,'balanced'))
    % Compare the default single current sample with every driven edge.
    xx=mesh.x(abs(mesh.x)<=edge+1e-10);
    fprintf('DIAGNOSTIC distributed taps %d\n',numel(xx)-1)
    for port=1:2
        level=(port-1)*z(dest);
        for cell_idx=1:numel(xx)-1
            name=sprintf('tap_%d_%03d',port,cell_idx);
            point=[mean(xx(cell_idx:cell_idx+1)) 0 level];
            CSX=AddProbe(CSX,name,1,'weight',1,'NormDir',0);
            CSX=AddBox(CSX,name,10,point,point);
        end
    end
end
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
