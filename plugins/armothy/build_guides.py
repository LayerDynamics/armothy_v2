"""Build both installed local viewers from one bounded native Fusion export."""
import argparse
import base64
import json
import re
import subprocess
from policy import ROOT,diagnostic_path,configure_environment


def main():
    parser=argparse.ArgumentParser();parser.add_argument('operation_id');args=parser.parse_args()
    if not re.fullmatch(r'[A-Za-z0-9_-]{1,100}',args.operation_id):raise ValueError('Invalid export operation ID')
    configure_environment()
    out=diagnostic_path('assembly-guide/'+args.operation_id);export=out/'export'
    assembly=json.loads((export/'assembly.json').read_text())
    groups=[('Base and J1','Base:1'),('Shoulder and upper arm','Segment:1'),('Electronics','Electronics:1'),('References','Reference:1')]
    steps=[];used=set()
    for title,prefix in groups:
        occurrences=list(dict.fromkeys(i['path'] for i in assembly['instances'] if i.get('visible') and i.get('path','').startswith(prefix)))
        if occurrences:
            steps.append({'title':title,'text':'Native geometry inspection group. Follow the maintained assembly instructions for insertion and fastening; this animation does not test collisions.',
                'dir':'auto','occs':occurrences});used.update(occurrences)
    remaining=list(dict.fromkeys(i.get('path') or 'root:'+i['partId'] for i in assembly['instances'] if i.get('visible') and i.get('path') not in used))
    if remaining:steps.append({'title':'Other native parts','text':'Inspect the native placement and applicable component instructions.','dir':'auto','occs':remaining})
    path=out/'steps.json';path.write_text(json.dumps({'schema':'fusion-assembly-steps/1','title':'Armothy native assembly inspection',
        'subtitle':'Inspect native part placements. Animation does not check collisions.',
        'finish':{'on':True,'title':'Inspection assembly','text':'These groups are for geometric inspection. Follow the maintained mechanical assembly instructions; this animation does not establish a collision-free insertion sequence.','view':'home'},
        'steps':steps},indent=2))
    source=ROOT/'tools/assembly-guide/skills'
    guide=out/'assembly-guide.html';editor=out/'parts-editor.html'
    subprocess.run(['node',str(source/'fusion-assembly-guide/scripts/build_viewer.mjs'),str(export),'--steps',str(path),'--out',str(guide),'--hide-mass'],check=True,cwd=ROOT)
    subprocess.run(['node',str(source/'fusion-parts-editor/scripts/build_editor.mjs'),str(export),str(editor)],check=True,cwd=ROOT)
    # Use the repository's bundled libraries for both viewers, including the
    # parts editor whose upstream template otherwise contacts a CDN.
    vendor=source/'fusion-assembly-guide/assets/vendor'
    def module(name):return 'data:text/javascript;base64,'+base64.b64encode((vendor/name).read_bytes()).decode()
    imports={'three':module('three.module.min.js'),
        'three/addons/controls/OrbitControls.js':module('OrbitControls.js'),
        'three/addons/environments/RoomEnvironment.js':module('RoomEnvironment.js')}
    text=editor.read_text()
    text,count=re.subn(r'<script type="importmap">.*?</script>',lambda _: '<script type="importmap">'+json.dumps({'imports':imports})+'</script>',text,count=1)
    if count!=1:raise RuntimeError('Parts editor import map changed; offline adaptation refused')
    text=text.replace('paste the result back to Claude, who will check it against the model and apply it.',
        'return the result to Armothy for review and guarded native application.')
    editor.write_text(text)
    (out/'viewer-build.json').write_text(json.dumps({'export':str(export),'guide':str(guide),'editor':str(editor),
        'parts':len(assembly['parts']),'instances':len(assembly['instances']),'browser_visual_review':'required',
        'limitations':'Diagnostic inspection groups and simplified native tessellation; no collision detection or qualified assembly sequence.'},indent=2))
    print(json.dumps({'guide':str(guide),'editor':str(editor),'parts':len(assembly['parts'])}))


if __name__=='__main__':main()
