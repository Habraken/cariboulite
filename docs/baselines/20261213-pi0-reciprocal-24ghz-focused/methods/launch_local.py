"""Stage and launch synchronized local sweep nodes; do not require live SSH during TX."""
import argparse,json,pathlib,shlex,subprocess,time
root=pathlib.Path(__file__).resolve().parent
parser=argparse.ArgumentParser();parser.add_argument('direction',choices=['original-to-board4','board4-to-original']);parser.add_argument('--pilot',action='store_true');args=parser.parse_args()
direction=args.direction;plan=json.loads((root/direction/('pilot-plan.json' if args.pilot else 'draft-plan.json')).read_text());plan.update(acquisition='autonomous-local-slots',slot_seconds=10.0,settle_seconds=2.5,measure_seconds=5)
run='hif24-local-'+('pilot-' if args.pilot else '')+direction+'-'+time.strftime('%Y%m%dT%H%M%SZ',time.gmtime());out=root/direction/run;out.mkdir()
(out/'plan.json').write_text(json.dumps(plan,indent=2)+'\n')
key='/Users/janhabraken/.ssh/id_ed25519_pi0a_trixie';opts=['-i',key,'-o','BatchMode=yes','-o','ConnectTimeout=10','-o','ServerAliveInterval=5','-o','ServerAliveCountMax=2']
for role in ('rx','tx'):
    host='pi@'+plan[role+'_ip']
    for path,remote in [(root/'node_sweep.py','/tmp/cl-hif2400-node.py'),(root/direction/'radio_helper.py','/tmp/cl-hif2400-'+direction+'.py'),(out/'plan.json','/tmp/'+run+'-plan.json')]:
        subprocess.run(['scp',*opts,str(path),host+':'+remote],check=True,timeout=30)
start_epoch=time.time()+30
(out/'launch.json').write_text(json.dumps({'run':run,'start_epoch':start_epoch,'direction':direction},indent=2)+'\n')
for role in ('rx','tx'):
    cmd=['python3','-u','/tmp/cl-hif2400-node.py',role,direction,run,'/tmp/'+run+'-plan.json',str(start_epoch)]
    command='nohup '+shlex.join(cmd)+' > '+shlex.quote('/tmp/'+run+'-'+role+'.log')+' 2>&1 < /dev/null & printf "Node PID: %s\\n" "$!"'
    subprocess.run(['ssh',*opts,'pi@'+plan[role+'_ip'],command],check=True,timeout=20)
(root/direction/'latest-local-run.txt').write_text(str(out)+'\n')
print(json.dumps({'run':run,'local_directory':str(out),'start_epoch':start_epoch,'planned':len(plan['frequencies'])},indent=2))
