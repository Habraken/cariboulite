"""Verify autonomous role logs without depending on live network sampling."""
import collections,csv,gzip,json,math,statistics,tarfile
from pathlib import Path
import sys
folder=Path(sys.argv[1]);planned=json.loads((folder/'plan.json').read_text());count=len(planned['frequencies']);roles={};errors=[];metas={};progress={}
for role in ('rx','tx'):
    with tarfile.open(folder/(role+'-host-artifacts.tar.gz')) as archive:
        def member(suffix):
            hits=[m for m in archive.getmembers() if m.isfile() and m.name.endswith(suffix)]
            assert len(hits)==1,(role,suffix,len(hits))
            return archive.extractfile(hits[0])
        metas[role]=json.load(member('/'+role+'/metadata.json'))
        with gzip.open(member('/'+role+'/status.jsonl.gz'),'rt') as f:
            final_status=None
            for line in f:final_status=json.loads(line)
        if not final_status or final_status['state']!='IDLE' or final_status['tx']['running']:
            errors.append('Radio did not confirm IDLE/unkey on release '+role)
        progress[role]=json.load(member('/'+role+'-node/progress.json'))
        if count>1 and progress[role]['state']!='complete':errors.append('Acquisition did not finish normally '+role)
        with gzip.open(member('/'+role+'-node/snapshots.jsonl.gz'),'rt') as f:raw=[json.loads(line) for line in f]
        if role=='rx':
            for line in member('/'+role+'/commands.jsonl'):
                command=json.loads(line)['request'].split()[2]
                if command.startswith('tx_'):errors.append('Receiver sent TX command')
        if metas[role]['board_uuid']=='c2440a8d-3852-4c44-b96f-1b64a962e7dc':
            if not metas[role].get('led1_off_verified'):errors.append('Missing #4 LED1-off verification')
            led_checks=[json.loads(line) for line in member('/'+role+'/led-state-checks.jsonl')]
            if len(led_checks)<count or any(v['pins']&2 for v in led_checks):errors.append('#4 LED1 idle-state checks failed')
            metas[role]['verified_idle_led_checks']=len(led_checks)
            shutdown=json.load(member('/'+role+'/led-verified-at-shutdown.json'))
            if int(shutdown['reply'].split()[-1])&2:errors.append('#4 LED1 high on release')
        expected_uuid=planned[role+'_board_uuid']
        if metas[role]['board_uuid']!=expected_uuid or metas[role]['source_commit']!=planned['source_commit']:errors.append('Identity/commit mismatch '+role)
    grouped=collections.defaultdict(list)
    for r in raw:grouped[r['point']].append(r)
    if set(grouped)!=set(range(1,count+1)):errors.append('Incomplete point coverage '+role)
    roles[role]=grouped
rows=[];excluded_window_samples=[]
for point,f in enumerate(planned['frequencies'],1):
    raw_rx=roles['rx'].get(point,[]);raw_tx=roles['tx'].get(point,[])
    window_start=progress['rx']['scheduled_start_epoch']+(point-1)*planned.get('slot_seconds',10.0)+planned.get('settle_seconds',2.5)
    window_end=window_start+planned.get('measure_seconds',5.0)
    rx=[v for v in raw_rx if window_start<=v['wall_time_s']<window_end]
    tx=[v for v in raw_tx if window_start<=v['wall_time_s']<window_end]
    for role,original,eligible in (('rx',raw_rx,rx),('tx',raw_tx,tx)):
        if len(original)!=len(eligible):excluded_window_samples.append({'role':role,'point':point,'frequency_hz':f['frequency_hz'],'raw_count':len(original),'retained_count':len(eligible),'window_start_epoch':window_start,'window_end_epoch':window_end})
    if len(rx)<15 or len(tx)<15:errors.append(f'Insufficient samples at {point}');continue
    for role,ss in (('rx',rx),('tx',tx)):
        snaps=[v['snapshot'] for v in ss]
        if any(b['sequence']<=a['sequence'] or b['monotonic_s']<=a['monotonic_s'] for a,b in zip(snaps,snaps[1:])):errors.append('Stale snapshots '+str(point))
        for v in ss:
            s=v['snapshot'];hz=f['frequency_hz'];cfg=s['config']
            if s['channel']!='RF24':errors.append('Wrong RF channel')
            if cfg['ctcss']['rx_frequency_hz']!=0 or cfg['ctcss']['tx_frequency_hz']!=0 or cfg['cdcss']['rx_code']!='off' or cfg['cdcss']['tx_code']!='off':errors.append('Unexpected tone squelch')
            if role=='rx' and (s['rx']['noise_enabled'] or s['rx']['carrier_enabled'] or not s['rx']['sinad']['enabled']):errors.append('RX measurement processing mismatch')
            if v['frequency_hz']!=hz or cfg['sample_rate_hz']!=1000000 or cfg['tx_sample_rate_hz']!=1000000:errors.append('Frequency/rate mismatch')
            if s['rx_mode']!='NBFM' or cfg['tx_mode']!='nbfm' or cfg['tx_deviation_hz']!=2500:errors.append('Mode/deviation mismatch')
            if role=='rx':
                if s['state']!='RX' or s['tx']['running'] or cfg['requested_frequency_hz']!=hz:errors.append('RX state mismatch')
            else:
                if s['state']!='TX' or not s['tx']['running'] or cfg['tx_frequency_hz']!=hz or cfg['tx_actual_power_dbm']!=0 or cfg['tx_power_dbm']!=0:errors.append('TX configuration mismatch')
                if cfg['tx_tone_hz']!=1000 or abs(cfg['tx_tone_amp']-.4)>1e-6:errors.append('Tone mismatch')
    # Both clocks are NTP synchronized; validate overlap independently for each RX sample.
    max_skew=max(min(abs(r['wall_time_s']-t['wall_time_s']) for t in tx) for r in rx)
    if max_skew>.4:errors.append(f'Unpaired acquisition times at {point}: {max_skew}')
    rss=[];sinad=[]
    for r in rx:
        s=r['snapshot'];v=s['hardware']['rf24']['registers'].get('RSSI')
        if isinstance(v,int) and v!=127:rss.append(v-256 if v>127 else v)
        v=s['rx']['sinad'].get('db')
        if isinstance(v,(int,float)) and math.isfinite(v):sinad.append(v)
    if len(rss)<15:errors.append('Insufficient RSSI '+str(point))
    new_errors={}
    for role,ss in (('rx',rx),('tx',tx)):
        keys=([('queue','drops'),('audio_queue','drops'),('playback','underruns'),('playback','write_errors'),('reader','errors'),('alignment','failures'),('alignment','invalid_frames')] if role=='rx' else [('driver','underrun_periods'),('writer','errors'),('queue','drops')])
        for a,b in keys:
            values=[v['snapshot'][role][a][b] for v in ss]
            delta=values[-1]-values[0]
            if delta or any(y<x for x,y in zip(values,values[1:])):new_errors[role+'.'+a+'.'+b]=delta
    rows.append({'phase':'matrix','point':point,'frequency_hz':f['frequency_hz'],'sample_rate_hz':1000000,'tx_power_dbm':0,'snapshots':len(rx),'tx_snapshots':len(tx),'raw_rx_snapshots':len(raw_rx),'raw_tx_snapshots':len(raw_tx),'rssi_mean_dbm':statistics.mean(rss) if rss else None,'sinad_mean_db':statistics.mean(sinad) if sinad else None,'sinad_valid_fraction':len(sinad)/len(rx),'transport_clean':not new_errors,'transport_errors':json.dumps(new_errors,sort_keys=True),'maximum_pair_skew_seconds':max_skew})
if rows:
    with (folder/'results.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=rows[0],lineterminator='\n');writer.writeheader();writer.writerows(rows)
record={'passed':not errors and len(rows)==count,'errors':errors,'planned':count,'completed':len(rows),'roles':progress,'metadata':metas,'transport_flagged':[r['point'] for r in rows if not r['transport_clean']],'excluded_window_samples':excluded_window_samples,'note':'Analysis retains only samples fetched inside the planned shared measurement windows. Raw data is preserved; at least 15 fresh samples per role and the 0.4 s pairing limit are required. Full matrices also require normal node completion and radio release.'}
(folder/'verification.json').write_text(json.dumps(record,indent=2)+'\n')
print(json.dumps({k:v for k,v in record.items() if k not in ('metadata','roles')},indent=2))
if not record['passed']:sys.exit(1)
