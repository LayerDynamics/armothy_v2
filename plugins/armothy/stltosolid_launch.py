"""Launch isolated stlToSolid with explicit input/output boundaries."""
import os
from pathlib import Path
import sys
from policy import ROOT,runtime_path,diagnostic_path,configure_environment
configure_environment()
out=diagnostic_path('stlToSolid');out.mkdir(parents=True,exist_ok=True)
os.environ.update(STLTOSOLID_MCP_ROOT=str(ROOT),STLTOSOLID_OUT=str(out),
    MPLCONFIGDIR=str(out/'matplotlib'),NUMBA_CACHE_DIR=str(out/'numba'))
python=runtime_path('toolkit/environments/stltosolid')/'bin/python'
os.execv(str(python),[str(python),'-B','-m','stl_to_solid_mcp','--root',str(ROOT),'--out',str(out),*sys.argv[1:]])
