"""Run a command with OS-enforced repo-only filesystem writes on macOS.

Read access to installed apps/libraries remains available. Child processes inherit
this sandbox. This cannot sandbox an already-running Fusion or Codex application.
"""
import argparse,json,os,subprocess,sys,time,uuid
from pathlib import Path
sys.dont_write_bytecode=True
from policy import ROOT,configure_environment,runtime_path,within_repo,diagnostic_path

def profile(registrations=()):
    rules='(version 1) (allow default) (deny file-write*) (allow file-write* (subpath '+json.dumps(str(ROOT))+'))'
    diag=diagnostic_path()
    if not diag.is_relative_to(ROOT):
        rules+=' (allow file-write* (subpath '+json.dumps(str(diag))+'))'
    for destination in registrations:
        rules+=' (allow file-write* (literal '+json.dumps(str(destination))+'))'
    return rules+' (allow file-write-data (literal "/dev/null") (literal "/dev/tty"))'
def main():
    p=argparse.ArgumentParser();p.add_argument('--shell');p.add_argument('--toolkit-registration',action='store_true');p.add_argument('argv',nargs=argparse.REMAINDER);a=p.parse_args()
    argv=['/bin/zsh','-f','-e','-o','pipefail','-c',a.shell] if a.shell is not None else a.argv
    if argv and argv[0]=='--':argv=argv[1:]
    if not argv:p.error('Supply --shell TEXT or -- COMMAND ARGS')
    if sys.platform!='darwin' or not Path('/usr/bin/sandbox-exec').exists():raise SystemExit('REPO_ONLY: no supported OS enforcement backend; refusing to run unsandboxed.')
    configure_environment()
    os.environ['ARMOTHY_WRITE_SANDBOX']='1'
    registrations=[]
    if a.toolkit_registration:
        expected=ROOT/'plugins/armothy/toolkit_install.py'
        if a.shell is not None or len(argv)!=4 or argv[1]!='-B' or Path(argv[2]).resolve()!=expected or argv[3] not in ('install','uninstall','verify'):
            p.error('Registration grants are restricted to the exact toolkit installer action')
        from toolkit_inventory import registration_plan
        registrations=[Path(row['destination']) for row in registration_plan()]
    receipt=diagnostic_path('commands/'+uuid.uuid4().hex);receipt.mkdir(parents=True)
    metadata={'argv':argv,'original_command':a.shell,'cwd':str(ROOT),'started_at':time.time(),'state':'running','tty':sys.stdout.isatty(),'enforcement':'macOS sandbox-exec file-write deny outside checkout'}
    (receipt/'receipt.json').write_text(json.dumps(metadata,indent=2))
    proc=subprocess.Popen(['/usr/bin/sandbox-exec','-p',profile(registrations),*argv],cwd=ROOT,env=os.environ.copy(),stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    with (receipt/'output.log').open('wb') as log:
        for block in iter(lambda:proc.stdout.read1(65536),b''):
            log.write(block);log.flush();sys.stdout.buffer.write(block);sys.stdout.buffer.flush()
    code=proc.wait();metadata.update(state='passed' if code==0 else 'failed',exit_code=code,finished_at=time.time(),capture_complete=True,child_tty=False)
    (receipt/'receipt.json').write_text(json.dumps(metadata,indent=2))
    print('\nArmothy command receipt: '+str(receipt/'receipt.json'),file=sys.stderr)
    return code
if __name__=='__main__':sys.exit(main())
