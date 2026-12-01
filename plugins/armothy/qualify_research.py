"""Small deterministic CPU acceptance case; no dataset or pretrained downloads."""
import importlib
import json
import os
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'plugins/armothy'))
from policy import configure_environment,diagnostic_path,runtime_path
configure_environment()
out=diagnostic_path('qualification/360FusionNeRF');out.mkdir(parents=True,exist_ok=True)
os.environ['MPLCONFIGDIR']=str(out/'matplotlib')
os.environ['TORCH_HOME']=str(out/'torch')
os.environ['WANDB_MODE']='disabled'
os.environ['HF_HOME']=str(out/'huggingface')
sys.path.insert(0,str(runtime_path('toolkit/research/360FusionNeRF')))
import torch
import clip
import run_nerf
from run_nerf_helpers import NeRF,get_embedder,sample_pdf

torch.manual_seed(7);torch.set_num_threads(2)
embed,channels=get_embedder(2)
network=NeRF(D=2,W=16,input_ch=channels,input_ch_views=0,use_viewdirs=False)
points=torch.linspace(-1,1,24).reshape(8,3)
raw=network(embed(points)).reshape(2,4,4)
depths=torch.linspace(.1,1,4).expand(2,4)
directions=torch.tensor([[0.,0.,1.],[0.,1.,0.]])
rgb,depth,gradient,weights=run_nerf.raw2outputs(raw,depths,directions)
assert rgb.shape==(2,3) and torch.isfinite(rgb).all()
assert torch.isfinite(weights).all() and (weights>=0).all()
pdf=sample_pdf(torch.tensor([[0.,1.,2.,3.]]),torch.tensor([[1.,1.,1.]]),4,det=True)
assert pdf.shape==(1,4) and torch.isfinite(pdf).all()
assert clip.tokenize(['Armothy geometry']).shape==(1,77)
result={'passed':True,'device':str(raw.device),'torch':torch.__version__,'rgb':rgb.detach().tolist(),
    'hierarchical_samples':pdf.tolist(),'clip_tokenizer':True,'pretrained_downloads':False,
    'scope':'Upstream NeRF forward pass, volumetric rendering, hierarchical sampling and bundled CLIP tokenizer; no full training or reconstruction qualification.'}
(out/'result.json').write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2))
