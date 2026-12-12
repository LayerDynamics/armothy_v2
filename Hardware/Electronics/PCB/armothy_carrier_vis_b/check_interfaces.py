"""Check the signed-off logical axis contract against a fresh KiCad XML export.

Read-only. Assumes standard ESP32-DevKitC V4 and BCM header orientation.
Signals are checked by function. Physical continuity remains a bench task.
"""
import argparse
import ast
from pathlib import Path
import re
import subprocess
import tempfile
from xml.etree import ElementTree as ET

HERE = Path(__file__).resolve().parent
CONTROL = HERE.parents[3] / 'Control'
BCM = {2:3,3:5,4:7,5:29,6:31,7:26,8:24,9:21,10:19,11:23,12:32,13:33,
       14:8,15:10,16:36,17:11,18:12,19:35,20:38,21:40,22:15,23:16,24:18,
       25:22,26:37,27:13}
ESP = {p:('J39',n) for n,p in enumerate(
    (None,None,36,39,34,35,32,33,25,26,27,14,12,None,13),1) if p is not None}
ESP.update({p:('J40',n) for n,p in enumerate(
    (None,23,22,1,3,21,None,19,18,5,17,16,4),1) if p is not None})


def expected():
    cpp=(CONTROL/'esp32/include/armothy_core.hpp').read_text()
    axes=re.findall(r'^\s*\{(\d+),\s*(\d+),\s*(true|false),.*?// J([1-7])\b',cpp,re.M)
    if [int(a[3]) for a in axes]!=list(range(1,8)) or {a[3] for a in axes if a[2]=='true'}!={'2','4','5'}:
        raise ValueError('recheck axis table and gravity group')
    gpio=ast.parse((CONTROL/'firmware/pi5_gpio.py').read_text())
    cfg={node.target.id:ast.literal_eval(node.value) for node in gpio.body
         if isinstance(node,ast.AnnAssign) and isinstance(node.target,ast.Name)
         and node.target.id in ('PI5_ENCODER_PINS','PI5_HOME_PINS','PI5_GRIPPER_COIL_PINS','PI5_EXT_ESTOP_PIN')}
    def pin(key):
        return int(re.search(r'\bPIN_'+key+r'\s*=\s*(\d+)',cpp)[1])
    for group in ('GRAVITY','OTHER'):
        yield (*ESP[pin('EN_'+group)],'EN_'+group)
    for step,direction,gravity,j in axes:
        for name,p,g in [('STEP',15,step),('DIR',16,direction)]:
            net=f'J{j}_{name}'
            yield (*ESP[int(g)],net)
            yield 'A'+j,p,net
        yield 'A'+j,9,'EN_GRAVITY' if gravity=='true' else 'EN_OTHER'
        for k,ch in enumerate('AB'):
            net=f'ENC_J{j}_{ch}'
            if int(j)<3:
                yield (*ESP[pin(f'J{j}_ENC_{ch}')],net)
            else:
                yield 'J5',BCM[cfg['PI5_ENCODER_PINS']['J'+j][k]],net
            if j!='7':
                yield 'J'+str(15+2*(int(j)-1)+k),2,net
        yield 'J5',BCM[cfg['PI5_HOME_PINS']['J'+j]],'HOME_J'+j
        if j!='7':
            yield 'J'+str(26+int(j)),1,'HOME_J'+j
    yield 'J5',BCM[cfg['PI5_HOME_PINS']['GRIPPER']],'HOME_GRIP'
    yield 'J5',BCM[cfg['PI5_EXT_ESTOP_PIN']],'EXT_ESTOP_IN'
    for k,b in enumerate(cfg['PI5_GRIPPER_COIL_PINS'],1):
        yield 'J5',BCM[b],f'GRIP_IN{k}'
    for ref in ('J37','J38'):
        for k,net in enumerate(('VBUS_S','USB_D-','USB_D+','USB_RET','SHIELD'),1):
            yield ref,k,net


def check(tree):
    bypin={}
    for net in tree.findall('./nets/net'):
        for n in net.findall('node'):
            key=(n.get('ref'),n.get('pin'))
            if key in bypin:
                raise ValueError(f'duplicate terminal {key}')
            bypin[key]=net.get('name').lstrip('/')
    required=list(expected())
    if len({(r,p) for r,p,_ in required})!=len(required):
        raise ValueError('overlapping controller assignments')
    issues=[]
    # Accept a separate logic connector with the complete external J7 interface.
    ports={r for r,_ in bypin if r.startswith('J') and r not in ('J5','J39','J40')}
    signals={'J7_STEP','J7_DIR','EN_OTHER','ENC_J7_A','ENC_J7_B','HOME_J7','GND'}
    external=[r for r in ports if signals <= {v for (j,_),v in bypin.items() if j==r}]
    if 'J41' in ports or external:
        required.extend(('J41',pin,net) for pin,net in enumerate(
            ('GND','J7_STEP','J7_DIR','EN_OTHER','ENC_J7_A','ENC_J7_B','HOME_J7'),1))
    if len(external)>1:
        issues.append('Ambiguous J7 logic headers')
    if len(external)==1 and not any(r=='A7' for r,_ in bypin):
        required=[entry for entry in required if entry[0]!='A7']
    for ref,p,net in required:
        actual=bypin.get((ref,str(p)),'ABSENT')
        if actual!=net:
            issues.append(f'{ref}.{p} requires {net}, found {actual}')
    for net in ('ENC_J7_A','ENC_J7_B','HOME_J7'):
        if not any(v==net and r in ports for (r,_),v in bypin.items()):
            issues.append(f'No separate connector for {net}')
    return issues


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--schematic',type=Path,default=HERE/'armothy_carrier_vis_b.kicad_sch')
    args=parser.parse_args()
    with tempfile.TemporaryDirectory() as work:
        xml=Path(work)/'carrier.xml'
        subprocess.run(['kicad-cli','sch','export','netlist','--format','kicadxml','-o',str(xml),
                        str(args.schematic.resolve())],check=True)
        failures=check(ET.parse(xml))
    for failure in failures:
        print(failure)
    print(f'{len(failures)} interface discrepancies. No physical qualification.')
    raise SystemExit(int(bool(failures)))
