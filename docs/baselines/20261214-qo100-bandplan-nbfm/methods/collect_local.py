"""Collect only completed node logs, retaining original data on both Pis."""
import argparse,json,pathlib,subprocess,sys,tarfile
root=pathlib.Path(__file__).resolve().parent
parser=argparse.ArgumentParser();parser.add_argument('direction',choices=['original-to-board4','board4-to-original']);args=parser.parse_args()
out=pathlib.Path((root/args.direction/'latest-local-run.txt').read_text().strip());plan=json.loads((out/'plan.json').read_text())
opts=['-i','/Users/janhabraken/.ssh/id_ed25519_pi0a_trixie','-o','BatchMode=yes','-o','ConnectTimeout=8','-o','ServerAliveInterval=3','-o','ServerAliveCountMax=2']
for role in ('rx','tx'):
    partial=out/(role+'-host-artifacts.tar.gz.partial')
    with partial.open('wb') as handle:
        command='tar -czf - -C /home/pi/src/cariboulite/build/pi0-sweeps '+out.name
        subprocess.run(['ssh',*opts,'pi@'+plan[role+'_ip'],command],stdout=handle,check=True,timeout=60)
    with tarfile.open(partial) as archive:
        members=archive.getmembers()
        p=next(m for m in members if m.isfile() and m.name.endswith('/'+role+'-node/progress.json'))
        status=json.load(archive.extractfile(p))
        if status['state']!='complete' or status['completed']!=len(plan['frequencies']):raise RuntimeError('Node did not complete '+role+': '+str(status))
    partial.replace(out/(role+'-host-artifacts.tar.gz'))
    print(role+' log archive collected: '+str(out/(role+'-host-artifacts.tar.gz')),flush=True)
subprocess.run([sys.executable,str(root/'verify_local_run.py'),str(out)],check=True)
print('Completed and independently verified: '+str(out),flush=True)
