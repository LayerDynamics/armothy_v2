"""Run from any working directory. KiCad 10 and Python 3.10+."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import re
import subprocess

ROOT=Path(__file__).resolve().parent
PCB=ROOT.parent
A=ROOT/'A5'/'Armothy_A5'
B=PCB/'armothy_carrier_vis_b'/'armothy_carrier_vis_b'


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def rows(file,key):
    with (ROOT/file).open() as f:
        items=list(csv.DictReader(f))
    d={r[key]:r for r in items}
    require(len(items)==len(d),f'duplicate {key} in {file}')
    return d


def footprint_data(board):
    result={}
    for fp in board.split('\n\t(footprint "')[1:]:
        fp=fp.split('\n\t)')[0]
        ref=re.search(r'\(property "Reference" "([^"]+)"',fp)[1]
        require(ref not in result,ref)
        result[ref]=(fp.split('"')[0],re.search(r'\(property "Value" "([^"]+)"',fp)[1],fp)
    return result


def inspect():
    baseline=(ROOT/'baseline.sha256').read_text().splitlines()
    require(len(baseline)==46,'baseline manifest changed')
    def matches(lines):
        for line in lines:
            digest,name=line.split('  ',1)
            if not (PCB/name).is_file() or hashlib.sha256((PCB/name).read_bytes()).hexdigest()!=digest:
                return False
        return True
    require(matches(baseline[:28]),'A4 or VIS-A changed')
    repo=(ROOT/'carrier_git.sha256').read_text().splitlines()
    files={str(p.relative_to(PCB)) for p in (PCB/'armothy_carrier/fab').rglob('*') if p.is_file() and p.name!='.DS_Store'}
    for label,entries in [('original workspace',baseline[28:]),('original Git tree',repo)]:
        if len(entries)==18 and {line.split('  ',1)[1] for line in entries}==files and matches(entries):
            print('Legacy fabrication identity:',label)
            break
    else:
        raise ValueError('Mixed or modified legacy fabrication outputs')
    register=rows('VISION_REMEDIATION_TRACKER.csv','ID')
    matrix=rows('VISION_VERIFICATION_MATRIX.csv','Test')
    expected={f'{g}{n:02}' for g,k in zip('ABCDEFG',[7,11,9,9,9,9,8]) for n in range(1,k+1)}
    require(set(register)==expected and set(matrix)=={'V-'+i for i in expected},'finding coverage')
    require({m['Requirement'] for m in matrix.values()}=={f'REQ-{i:02}' for i in range(1,17)},'requirements')
    for i,r in register.items():
        m=matrix['V-'+i]
        require(m['Requirement']==r['Requirement'] and m['Acceptance']==r['Acceptance'],i)
        if r['Status']=='VERIFIED':
            require(m['Result']=='PASS' and m['Measurement'] and m['Evidence'] and 'pending' not in r['Reviewer'].lower(),i)
    bom=rows('A5/BOM.csv','Reference')
    buy=rows('A5/PURCHASING.csv','Reference')
    board=A.with_suffix('.kicad_pcb').read_text()
    fp=footprint_data(board)
    require(set(bom)==set(fp) and len(fp)==115,'A5 placement count')
    require(set(buy)=={r for r in bom if not r.startswith(('TP','H'))}|{'Mate-J3','Mate-J4'},'procurement')
    for r,(name,value,body) in fp.items():
        require((name,value)==(bom[r]['Footprint'],bom[r]['Value']),r+' mismatch')
        if r in buy:
            require('(model "' in body,r+' missing body')
            parts=[buy[r]['MPN']]
            if 'Mate-'+r in buy:
                parts.append(buy['Mate-'+r]['MPN'])
            require(' + '.join(parts)==bom[r]['Selection'],r+' purchase mismatch')
    for r,x in [('J3',115),('J4',157)]:
        require(buy['Mate-'+r]['MPN']=='KLT-E4MPF-OV9281 V8.0',r)
    base=footprint_data((ROOT/'A4/Armothy_A4.kicad_pcb').read_text())
    for ref,datum in [('J3','115 100.3'),('J4','157 100.3'),('U30','136 98'),('U40','135.9 84.9 90')]:
        body=fp[ref][2]
        require(f'(at {datum})' in body.split('(property')[0] and '(layer "F.Cu")' in body.split('(property')[0],ref+' pose')
        require(body.split('(model ')[1:]==base[ref][2].split('(model ')[1:],ref+' model placement')
        model=re.search(r'ArmothyVision.3dshapes/([^"]+)',body)[1]
        require((ROOT/'A5/ArmothyVision.3dshapes'/model).read_bytes()==(ROOT/'A4/ArmothyVision.3dshapes'/model).read_bytes(),ref+' optical model')
    for stem in (A,B):
        for ext in ('.kicad_pcb','.kicad_sch','.kicad_pro'):
            data=stem.with_suffix(ext).read_text()
            require(not re.search(r'SC0893|IMX708|SA31VA30P|Raspberry Pi Camera',data,re.I),str(stem))
        pro=json.loads(stem.with_suffix('.kicad_pro').read_text())
        for section,name in [(pro['board']['design_settings'],'drc'),(pro['erc'],'erc')]:
            require(not section.get(name+'_exclusions') and 'ignore' not in section['rule_severities'].values(),name)
    for label in ['HOST USB','WRIST USB','VIS-B']:
        require(f'(gr_text "{label}"' in B.with_suffix('.kicad_pcb').read_text(),label)
    print('46 baseline hashes, 62 findings, 16 requirements, 115 placements and 106 purchase positions checked')


def strict(out):
    out=out.resolve()
    require(out.is_relative_to(Path.home()/'.codex/artifacts'),'use an evidence directory')
    out.mkdir(parents=True,exist_ok=True)
    for stem in (A,B):
        for mode in ['saved','refill','erc']:
            report=out/(stem.name+'-'+mode+'.rpt')
            args=(['sch','erc'] if mode=='erc' else ['pcb','drc','--all-track-errors','--schematic-parity'])
            if mode=='refill':
                args.append('--refill-zones')
            subprocess.run(['kicad-cli',*args,'--severity-all','--exit-code-violations','-o',report,
                         stem.with_suffix('.kicad_sch' if mode=='erc' else '.kicad_pcb')],check=True)
            text=report.read_text()
            require(re.search(r'Ignored checks[^\n]*\n\s*- None',text),str(report))
            require(not re.search(r'^\[',text,re.M),str(report))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--strict',type=Path)
    opts=parser.parse_args()
    inspect()
    if opts.strict:
        strict(opts.strict)
