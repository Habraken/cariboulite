import socket,time,pathlib,json,os,signal,subprocess
root=pathlib.Path('/home/pi/src/cariboulite');base=root/'build/tx-start-investigation-20261128';base.mkdir(exist_ok=True)
controller=root/'build/hid-ptt-general-20261128';pid=int((controller/'ptt-controller.pid').read_text())
proc=pathlib.Path('/proc',str(pid));args=[v.decode() for v in (proc/'cmdline').read_bytes().split(b'\0') if v]
os.kill(pid,signal.SIGTERM);end=time.monotonic()+8
while (proc/'exe').exists():
 assert time.monotonic()<end;time.sleep(.1)
c=socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET);c.settimeout(10);c.connect('/tmp/cariboulite-cw-link-20261128/control.sock')
s=socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET);s.settimeout(2);s.connect('/tmp/cariboulite-cw-link-20261128/status.sock')
seq=0;latest=None;results=[];trace=[];phase='baseline-mic'
out=(base/(phase+'-samples.jsonl')).open('w',buffering=1)
def command(text):
 global seq
 seq+=1;c.send(f'v2 {seq} {text}\n'.encode());r=c.recv(4096).decode();trace.append(dict(t=time.time(),command=text,reply=r));assert ' OK ' in r,(text,r);return int(r.split()[4])
def until(g,predicate,timeout=12):
 global latest
 end=time.monotonic()+timeout
 while time.monotonic()<end:
  latest=json.loads(s.recv(262144));x=latest
  out.write(json.dumps(dict(t=x['realtime_s'],state=x['state'],control=x['control'],driver=x['tx']['driver'],writer=x['tx']['writer'],fault=x['tx']['fault'],hardware=x['hardware']))+'\n')
  if x['control']['config_generation']>=g and predicate(x):return x
 raise RuntimeError(('timeout',latest['state'],latest['tx']['fault']))
def rx(x):return x['state']=='RX' and not x['control']['transition'] and (x['rx']['reader'] or {}).get('samples',0)>50000
try:
 command('tx_source mic')
 for cycle in range(1,61):
  delay=[.02,.05,.2,.5,2][(cycle-1)%5];time.sleep(delay)
  before=time.monotonic();g=command('tx_start')
  x=until(g,lambda x:x['state']=='FAULT' or (x['state']=='TX' and not x['control']['transition']))
  elapsed=time.monotonic()-before
  if x['state']=='FAULT':
   (base/(phase+'-fault.json')).write_text(json.dumps(x,indent=2));results.append(dict(cycle=cycle,idle_s=delay,success=False,start_s=elapsed,fault=x['tx']['fault']));print('FAULT at cycle',cycle,flush=True);break
  assert x['tx']['driver']['completed_periods']>0 and x['tx']['writer']['samples']>0
  time.sleep(.12)
  g=command('tx_stop');y=until(g,rx)
  results.append(dict(cycle=cycle,idle_s=delay,success=True,start_s=elapsed,periods=x['tx']['driver']['completed_periods'],underruns=x['tx']['driver']['underrun_periods']))
  if cycle%10==0:print('baseline',cycle,'successful starts',flush=True)
finally:
 try:
  g=command('tx_stop');until(g,lambda x:not x['control']['transition'] and not x['tx']['requested'])
  if latest['state']=='FAULT':g=command('stop');until(g,lambda x:x['state']=='IDLE')
  command('tx_source mic')
  if latest['state']!='RX':g=command('start');until(g,rx)
 except Exception as e:print('Cleanup:',repr(e),flush=True)
 (base/(phase+'-results.json')).write_text(json.dumps(results,indent=2));(base/(phase+'-commands.json')).write_text(json.dumps(trace,indent=2));out.close();c.close();s.close()
 with (controller/'ptt-controller.log').open('a') as log:
  p=subprocess.Popen(args,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
 (controller/'ptt-controller.pid').write_text(str(p.pid))
print(json.dumps(dict(trials=len(results),failures=sum(not r['success'] for r in results),final_state=latest['state']),indent=2),flush=True)
