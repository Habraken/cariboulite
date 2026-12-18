import csv,json,math,statistics
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
root=Path(__file__).resolve().parent
summary={};groups={}
fig,axes=plt.subplots(2,1,figsize=(12,8),sharex=True,constrained_layout=True)
for direction,color,label in [('original-to-board4','#0072B2','Original TX → #4 RX'),('board4-to-original','#CC79A7','#4 TX → original RX')]:
    run=root/direction
    verified=json.loads((run/'verification.json').read_text())
    assert verified['passed'],direction
    with (run/'results.csv').open() as f:rows=[r for r in csv.DictReader(f) if r['phase']=='matrix']
    assert len(rows)==223 and len({r['frequency_hz'] for r in rows})==223
    rows.sort(key=lambda r:int(r['frequency_hz']));groups[direction]=rows
    rss=[float(r['rssi_mean_dbm']) for r in rows]
    sinad=[float(r['sinad_mean_db']) for r in rows if r['sinad_mean_db']]
    summary[direction]={'run':verified['roles']['rx']['run'],'source_commit':verified['metadata']['rx']['source_commit'],'tx_board_uuid':verified['metadata']['tx']['board_uuid'],'rx_board_uuid':verified['metadata']['rx']['board_uuid'],'points':len(rows),'rssi_range_dbm':[min(rss),max(rss)],'rssi_median_dbm':statistics.median(rss),'sinad_range_db':[min(sinad),max(sinad)] if sinad else None,'sinad_median_db':statistics.median(sinad) if sinad else None,'points_with_sinad':len(sinad),'transport_flagged_points':[int(r['point']) for r in rows if r['transport_clean'].lower()!='true'],'at_2400mhz':next(r for r in rows if int(r['frequency_hz'])==2400000000),'near_2400mhz':{r['frequency_hz']:r for r in rows if int(r['frequency_hz']) in (2399900000,2400000000,2400100000)}}
    for ax,key in zip(axes,('rssi_mean_dbm','sinad_mean_db')):
        x=[int(r['frequency_hz'])/1e6 for r in rows];y=[float(r[key]) if r[key] else math.nan for r in rows]
        ax.plot(x,y,'.-',ms=3,lw=.9,color=color,label=label)
        flagged=[r for r in rows if r['transport_clean'].lower()!='true' and r[key]]
        if flagged:ax.scatter([int(r['frequency_hz'])/1e6 for r in flagged],[float(r[key]) for r in flagged],facecolors='none',edgecolors=color,s=60)
for ax in axes:
    ax.grid(alpha=.25);ax.legend();ax.axvline(2400,color='#666666',lw=.8,ls='--')
    for hz in (2385,2495):ax.axvline(hz,color='#999999',lw=.7,ls=':')
axes[0].set_ylabel('Receiver RSSI (dBm)');axes[1].set_ylabel('Estimated SINAD (dB)');axes[1].set_xlabel('Requested RF frequency (MHz)')
fig.suptitle('Original ↔ reconstruction #4 · focused 2.4 GHz NBFM sweep\n1 MS/s · 0 dBm requested TX · nominal 80 dB HiF link')
fig.supxlabel('223 frequencies per direction. #4 uses LED1-off firmware. Gaps indicate unavailable SINAD; open circles mark transport flags.',fontsize=9)
fig.savefig(root/'reciprocal-24ghz-rssi-sinad.png',dpi=180)
(root/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary,indent=2))
# Resolve the target-frequency dip with the 100 kHz-spaced samples.
zoom,detail=plt.subplots(2,1,figsize=(10,6),sharex=True,constrained_layout=True)
for direction,color,label in [('original-to-board4','#0072B2','Original TX → #4 RX'),('board4-to-original','#CC79A7','#4 TX → original RX')]:
    selected=[r for r in groups[direction] if 2399000000<=int(r['frequency_hz'])<=2401000000]
    for ax,key in zip(detail,('rssi_mean_dbm','sinad_mean_db')):
        ax.plot([int(r['frequency_hz'])/1e6 for r in selected],[float(r[key]) if r[key] else math.nan for r in selected],'.-',ms=5,lw=1,color=color,label=label)
for ax in detail:
    ax.grid(alpha=.25);ax.legend();ax.axvline(2400,color='#666666',lw=.8,ls='--');ax.ticklabel_format(axis='x',style='plain',useOffset=False)
detail[0].set_ylabel('Receiver RSSI (dBm)');detail[1].set_ylabel('Estimated SINAD (dB)');detail[1].set_xlabel('Requested RF frequency (MHz)');detail[1].set_xticks([2399,2399.5,2400,2400.5,2401])
zoom.suptitle('NBFM around 2400 MHz · 1 MS/s · 0 dBm requested TX · 80 dB HiF link')
zoom.savefig(root/'reciprocal-2400mhz-detail.png',dpi=180)
