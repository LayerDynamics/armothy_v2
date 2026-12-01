"""Launch the repo-owned server using the repo-local runtime."""
import os,sys
from pathlib import Path
sys.dont_write_bytecode=True
from policy import ROOT,configure_environment,runtime_path
configure_environment()
# Resolve containment of the venv directory, not its interpreter symlink to Python.
python=ROOT/'.armothy-runtime/venv/bin/python'
if not python.exists():raise SystemExit('Run python3.12 plugins/armothy/install.py from the Armothy checkout first.')
os.chdir(ROOT)
os.execv(str(python),[str(python),'-B',str(ROOT/'plugins/armothy/server.py')])
