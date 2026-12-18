"""Plot verified conducted NBFM measurements across QO-100 operating segments."""
import csv,json,math,statistics
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
root=Path(__file__).resolve().parent
summary={};groups={};segments=None
for direction in ('original-to-board4','board4-to-original'):
    folder=root/direction
    marker=folder/'latest-local-run.txt'
    run=Path(marker.read_text().strip()) if marker.exists() else folder
    verification=json.loads((run/'verification.json').read_text());assert verification['passed']
    plan=json.loads((run/'plan.json').read_text());segments=plan['bandplan_segments']
    with (run/'results.csv').open() as f:rows=list(csv.DictReader(f))
    assert len(rows)==len(plan['frequencies'])==123
    assert {int(r['frequency_hz']) for r in rows}=={p['frequency_hz'] for p in plan['frequencies']}
    rows.sort(key=lambda r:int(r['frequency_hz']));groups[direction]=rows
    bands={}
    for segment in segments:
        selected=[r for r in rows if segment['start_hz']<=int(r['frequency_hz'])<=segment['end_hz']]
        numeric=[r for r in selected if r['sinad_mean_db']]
        bands[segment['name']]={'points':len(selected),'rssi_min_dbm':min(float(r['rssi_mean_dbm']) for r in selected),'rssi_median_dbm':statistics.median(float(r['rssi_mean_dbm']) for r in selected),'rssi_max_dbm':max(float(r['rssi_mean_dbm']) for r in selected),'valid_sinad_points':len(numeric),'minimum_sinad_db':min(float(r['sinad_mean_db']) for r in numeric) if numeric else None,'median_sinad_db':statistics.median(float(r['sinad_mean_db']) for r in numeric) if numeric else None,'maximum_sinad_db':max(float(r['sinad_mean_db']) for r in numeric) if numeric else None,'minimum_at_hz':int(min(numeric,key=lambda r:float(r['sinad_mean_db']))['frequency_hz']) if numeric else None}
    summary[direction]={'run':verification['roles']['rx']['run'],'source_commit':verification['metadata']['rx']['source_commit'],'points':len(rows),'valid_sinad_points':sum(bool(r['sinad_mean_db']) for r in rows),'transport_flagged_points':verification['transport_flagged'],'bands':bands,'representative_points':{r['frequency_hz']:r for r in rows if int(r['frequency_hz']) in (2400005000,2400006000,2400007000,2400008000,2400009000,2400010000,2400020000,2400030000,2400040000,2400100000,2400150000,2400200000,2400245000,2400255000,2400300000,2400350000,2400365000,2400490000)}}
fig,axes=plt.subplots(2,1,figsize=(12,8),sharex=True,constrained_layout=True)
colors={'original-to-board4':'#0072B2','board4-to-original':'#CC79A7'}
labels={'original-to-board4':'Original TX → #4 RX','board4-to-original':'#4 TX → original RX'}
for direction,rows in groups.items():
    for ax,key in zip(axes,('rssi_mean_dbm','sinad_mean_db')):
        x=[];y=[];previous=None
        for row in rows:
            hz=int(row['frequency_hz'])
            if previous is not None and hz-previous>5000:x.append(math.nan);y.append(math.nan)
            x.append((hz-2400000000)/1000);y.append(float(row[key]) if row[key] else math.nan);previous=hz
        ax.plot(x,y,'.-',ms=3,lw=.9,color=colors[direction],label=labels[direction])
for ax in axes:
    ax.grid(alpha=.25);ax.legend()
    for i,segment in enumerate(segments):
        a=(segment['start_hz']-2400000000)/1000;b=(segment['end_hz']-2400000000)/1000
        ax.axvspan(a,b,color='#4c78a8' if i%2==0 else '#aaaaaa',alpha=.06)
for segment in segments:
    a=(segment['start_hz']-2400000000)/1000;b=(segment['end_hz']-2400000000)/1000
    axes[0].text((a+b)/2,1.01,segment['name'],transform=axes[0].get_xaxis_transform(),ha='center',fontsize=8)
axes[0].set_ylabel('Receiver RSSI (dBm)');axes[1].set_ylabel('Estimated SINAD (dB)');axes[1].set_xlabel('Uplink offset above 2400 MHz (kHz)')
fig.suptitle('QO-100 operating segments · conducted NBFM benchmark\n1 MS/s · 0 dBm requested TX · nominal 80 dB HiF link')
fig.supxlabel('123 frequencies per direction. CW: 1 kHz spacing; other segments: 5 kHz. Unmeasured reserved gaps remain blank.',fontsize=9)
fig.savefig(root/'qo100-bandplan-rssi-sinad.png',dpi=180)
zoom,detail=plt.subplots(2,1,figsize=(10,6),sharex=True,constrained_layout=True)
for direction,rows in groups.items():
    selected=[r for r in rows if int(r['frequency_hz'])<=2400040000]
    for ax,key in zip(detail,('rssi_mean_dbm','sinad_mean_db')):
        ax.plot([(int(r['frequency_hz'])-2400000000)/1000 for r in selected],[float(r[key]) if r[key] else math.nan for r in selected],'.-',ms=4,color=colors[direction],label=labels[direction])
for ax in detail:ax.grid(alpha=.25);ax.legend()
detail[0].set_ylabel('Receiver RSSI (dBm)');detail[1].set_ylabel('Estimated SINAD (dB)');detail[1].set_xlabel('Uplink offset above 2400 MHz (kHz)')
zoom.suptitle('CW allocation 2400.005–2400.040 MHz · conducted NBFM benchmark')
zoom.savefig(root/'qo100-cw-segment-detail.png',dpi=180)
(root/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary,indent=2))
