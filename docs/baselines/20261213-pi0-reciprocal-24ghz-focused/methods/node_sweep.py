"""Autonomous local acquisition; RF windows do not depend on Ethernet."""
import csv,gzip,json,math,os,pathlib,select,signal,statistics,subprocess,sys,time,traceback
role,direction,run,plan_path,start_text=sys.argv[1:]
assert role in ('rx','tx')
plan=json.loads(pathlib.Path(plan_path).read_text());start_epoch=float(start_text)
root=pathlib.Path('/home/pi/src/cariboulite');out=root/'build/pi0-sweeps'/run/(role+'-node');out.mkdir(parents=True)
helper='/tmp/cl-hif2400-'+direction+'.py'
log=(out/'helper.log').open('w');raw=gzip.open(out/'snapshots.jsonl.gz','wt',compresslevel=1)
proc=subprocess.Popen([sys.executable,'-u',helper,role,run],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=log,text=True,bufsize=1,start_new_session=True)
progress={'state':'starting','role':role,'direction':direction,'run':run,'completed':0,'planned':len(plan['frequencies']),'scheduled_start_epoch':start_epoch}
points=[];mono_base=time.monotonic();wall_base=time.time();origin=mono_base+(start_epoch-wall_base)
def wall():return wall_base+time.monotonic()-mono_base
def publish():
    progress['updated_epoch']=wall();temp=out/'progress.tmp';temp.write_text(json.dumps(progress,indent=2)+'\n');temp.replace(out/'progress.json')
def receive(timeout=35):
    if not select.select([proc.stdout],[],[],timeout)[0]:raise RuntimeError('Local helper response timeout')
    line=proc.stdout.readline()
    if not line:raise RuntimeError('Local helper exited '+str(proc.poll()))
    reply=json.loads(line)
    if not reply.get('ok'):raise RuntimeError(str(reply))
    return reply
def rpc(**request):
    proc.stdin.write(json.dumps(request)+'\n');proc.stdin.flush();return receive()
def waituntil(deadline):
    while time.monotonic()<deadline:time.sleep(min(.05,deadline-time.monotonic()))
def stop_signal(signum,frame):raise KeyboardInterrupt(str(signum))
for sig in (signal.SIGTERM,signal.SIGINT,signal.SIGHUP):signal.signal(sig,stop_signal)
try:
    ready=receive();(out/'ready.json').write_text(json.dumps(ready,indent=2)+'\n')
    progress['state']='ready';publish()
    assert time.monotonic()<origin-2,'Missed scheduled start; no transmission permitted'
    for index,f in enumerate(plan['frequencies']):
        slot=origin+index*float(plan.get('slot_seconds',10.0));waituntil(slot)
        assert time.monotonic()<slot+1,'Missed slot; aborting without transmitting'
        hz=f['frequency_hz'];req={'op':'configure','hz':hz,'rate':1000000}
        p=rpc(**req)['snapshot']
        if role=='tx':assert p['state']=='TX' and p['tx']['running']
        else:assert p['state']=='RX' and not p['tx']['running']
        waituntil(slot+2.5)
        gate=rpc(op='status',wait=.005)['snapshot'];sequence=gate['sequence'];gate_mono=gate['monotonic_s']
        samples=[];nextpoll=slot+2.5
        while time.monotonic()<slot+7.5:
            reply=rpc(op='status',wait=.005);s=reply['snapshot']
            if s['sequence']>sequence and s['monotonic_s']>gate_mono:
                sequence=s['sequence'];gate_mono=s['monotonic_s']
                assert s['config']['sample_rate_hz']==1000000 and s['config']['tx_sample_rate_hz']==1000000
                assert s['rx_mode']=='NBFM' and s['config']['tx_mode']=='nbfm'
                key='tx_frequency_hz' if role=='tx' else 'requested_frequency_hz'
                assert s['config'][key]==hz
                if role=='tx':
                    assert s['state']=='TX' and s['tx']['running'] and s['config']['tx_actual_power_dbm']==0 and not s['tx'].get('fault')
                else:assert s['state']=='RX' and not s['tx']['running'] and s['rx']['sinad']['enabled']
                sample={'point':index+1,'frequency_hz':hz,'wall_time_s':wall(),'snapshot':s};samples.append(sample);raw.write(json.dumps(sample,separators=(',',':'))+'\n')
            nextpoll+=.2;waituntil(nextpoll)
        if role=='tx':rpc(op='off')
        assert len(samples)>=15,'Too few fresh local snapshots: '+str(len(samples))
        raw.flush();rss=[];sinad=[]
        for sample in samples:
            s=sample['snapshot'];v=s['hardware']['rf24']['registers'].get('RSSI')
            if isinstance(v,int) and v!=127:rss.append(v-256 if v>127 else v)
            v=s['rx']['sinad'].get('db')
            if isinstance(v,(int,float)) and math.isfinite(v):sinad.append(v)
        keys=([('queue','drops'),('audio_queue','drops'),('playback','underruns'),('playback','write_errors'),('reader','errors'),('alignment','failures'),('alignment','invalid_frames')] if role=='rx' else [('driver','underrun_periods'),('writer','errors'),('queue','drops')])
        counters={}
        for a,b in keys:
            values=[v['snapshot'][role][a][b] for v in samples]
            counters[a+'.'+b]={'first':values[0],'last':values[-1],'delta':values[-1]-values[0],'reset':any(y<x for x,y in zip(values,values[1:]))}
        row={'point':index+1,'frequency_hz':hz,'snapshots':len(samples),'sample_rate_hz':1000000,'tx_power_dbm':0,'first_wall_time_s':samples[0]['wall_time_s'],'last_wall_time_s':samples[-1]['wall_time_s'],'transport_clean':not any(v['delta'] or v['reset'] for v in counters.values()),'counters':counters}
        if role=='rx':row.update(rssi_mean_dbm=statistics.mean(rss) if rss else None,sinad_mean_db=statistics.mean(sinad) if sinad else None,sinad_valid_fraction=len(sinad)/len(samples))
        with (out/'results.jsonl').open('a') as f:f.write(json.dumps(row)+'\n')
        points.append(row);progress.update(state='running',completed=len(points),last_frequency_hz=hz,last_result=row);publish()
    progress['state']='complete'
except BaseException as exc:
    progress.update(state='failed',error=str(exc));(out/'exception.txt').write_text(traceback.format_exc())
finally:
    if proc.poll() is None:
        try:rpc(op='shutdown')
        except BaseException:pass
        try:proc.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid,signal.SIGTERM)
            try:proc.wait(timeout=15)
            except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
    raw.close();log.close();publish()
    print(json.dumps(progress),flush=True)
if progress['state']!='complete':sys.exit(1)
