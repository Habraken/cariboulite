import argparse,pathlib,json,re,hashlib,numpy as np
p=argparse.ArgumentParser();p.add_argument('directory',type=pathlib.Path);args=p.parse_args();base=args.directory
ref=json.loads((base/'reference.json').read_text());reference=ref['reference_hz'];fs=1000000;n=1048576;win=np.hanning(n);freq=np.fft.fftfreq(n,1/fs);out={'board_uuid':ref['board_uuid'],'reference_hz':reference,'actual_sample_rate_hz':fs,'captures':[],'eeprom_written':False}
ansi=re.compile(rb'\x1b(?:\[[0-?]*[ -/]*[@-~]|\][^\x07]*(?:\x07|\x1b\\)|[()][A-Z0-9]|[=>])')
for d in sorted(base.glob('rx*')):
 planned=next(c for c in ref['captures'] if pathlib.Path(c['directory']).name==d.name);reference=planned['reference_hz']
 m=json.loads((d/'metadata.json').read_text());assert m['status']=='complete' and m['rate_display_verified'] and m['sample_rate']==fs
 raw=(d/'rx_iq.cs16').read_bytes();assert len(raw)==m['bytes'];iq=np.frombuffer(raw,dtype='<i2').reshape(-1,2)
 log=ansi.sub(b'',(d/'application.log').read_bytes()).decode(errors='replace');assert re.search(r'IQ_CAPTURE_COMPLETE samples=\d+ bytes=\d+ failed=0',log)
 assert 'TX 1 / RX 1 MS/s' in log
 pairs=re.findall(r'Frequency setting CH: 1, Wanted: ([0-9.]+) Hz, Set: ([0-9.]+) Hz',log);matches=[float(b) for a,b in pairs if abs(float(a)-m['frequency_hz'])<.1];assert matches;nominal=matches[-1]
 z=iq[1000000:1000000+n,0].astype(float)+1j*iq[1000000:1000000+n,1];power=abs(np.fft.fft((z-z.mean())*win))**2;mask=(np.abs(freq)<50000)&(np.abs(freq)>20);k=int(np.argmax(np.where(mask,power,0)));f0=float(freq[k]);select=(freq>f0-1000)&(freq<f0+1000)
 estimates=[];phase_rows=[]
 for start in np.linspace(2000000,len(iq)-n,24,dtype=int):
  z=iq[start:start+n,0].astype(float)+1j*iq[start:start+n,1];power=abs(np.fft.fft((z-z.mean())*win))**2;k=int(np.argmax(np.where(select,power,0)));v=np.log(np.maximum(power[[(k-1)%n,k,(k+1)%n]],1e-30));delta=.5*(v[0]-v[2])/(v[0]-2*v[1]+v[2]);f=(k+delta)*fs/n;estimates.append(float(f-fs if f>fs/2 else f))
 centre=float(np.median(estimates));t=np.arange(n)/fs
 for start in range(1000000,len(iq)-n,n):
  z=iq[start:start+n,0].astype(float)+1j*iq[start:start+n,1];z*=np.exp(-2j*np.pi*centre*t);s=np.fft.fft(z);s[np.abs(freq)>100]=0;z=np.fft.ifft(s);sl=slice(n//10,-n//10);ph=np.unwrap(np.angle(z[sl]));tm=t[sl];a,b=np.polyfit(tm,ph,1);res=ph-(a*tm+b);phase_rows.append({'carrier_hz':float(centre+a/(2*np.pi)),'residual_rms_rad':float(np.sqrt(np.mean(res**2)))})
 out['captures'].append({'receiver_requested_hz':m['frequency_hz'],'driver_nominal_readback_hz':nominal,'samples':len(iq),'seconds_of_samples':len(iq)/fs,'sample_rate_verified':True,'capture_completed_cleanly':True,'sha256':hashlib.sha256(raw).hexdigest(),'zero_read_timeout_messages':m['smi_read_timeout_messages'],'fifo_drop_counts':sorted(set(map(int,re.findall(r'drops:(\d+)',log)))),'failed_reads':log.count('SMI reading operation failed'),'synchronization_errors':log.count('SMI data synchronization failed'),'carrier_iq_median_hz':centre,'carrier_iq_p05_p95_hz':np.percentile(estimates,[5,95]).tolist(),'quantization_adjusted_indicated_error_hz':nominal+centre-reference,'fft_bin_hz':fs/n,'phase_crosscheck':phase_rows,'window_estimates_hz':estimates})
 row=out['captures'][-1];row.update(directory=d.name,reference_hz=reference,harmonic_order=planned['harmonic_order'],sequence_index=planned['sequence_index'])
 row['adc_rail_fraction']=float(np.mean((iq<=-4096)|(iq>=4095)))
 noise=np.median(power[(abs(freq)>2000)&(abs(freq-centre)>2000)&(abs(freq)<50000)])
 row['peak_above_noise_bin_db']=float(10*np.log10(power[k]/noise))
 row['phase_carrier_min_max_hz']=[min(r['carrier_hz'] for r in phase_rows),max(r['carrier_hz'] for r in phase_rows)]
 print(d.name,'IQ carrier',centre,'adjusted indicated error',nominal+centre-reference,flush=True)
# Fit indicated error E = a + b * nominal_tuner_MHz. Actual tuner error has opposite sign.
rows=out['captures']
x=np.array([r['driver_nominal_readback_hz']/1e6 for r in rows]);y=np.array([r['quantization_adjusted_indicated_error_hz'] for r in rows])
A=np.column_stack([np.ones(len(x)),x]);coef=np.linalg.lstsq(A,y,rcond=None)[0];res=y-A@coef
out['fit_indicated_error']={'intercept_hz':float(coef[0]),'slope_ppm':float(coef[1]),'rms_residual_hz':float(np.sqrt(np.mean(res**2))),'max_abs_residual_hz':float(max(abs(res))),'residuals_hz':res.tolist()}
# Actual tuner error is -E; nominal frequency comes from register-derived driver readback.
scale=1-coef[1]*1e-6
out['actual_tuner_model']={'offset_hz':float(-coef[0]),'error_ppm':float(-coef[1]),'formula':'actual_hz = offset_hz + requested_hz * (1 + error_ppm * 1e-6)','application':'command_hz = (target_hz + indicated_intercept_hz) / (1 - indicated_slope_ppm * 1e-6)','scope':'Provisional RX HiF low converted region; nominal register readback used; source frequency and IQ sample clock uncertainty not independently measured'}
for r,e in zip(rows,res):r['fit_residual_hz']=float(e)
first=[r['quantization_adjusted_indicated_error_hz'] for r in rows if r['sequence_index']==0];last=[r['quantization_adjusted_indicated_error_hz'] for r in rows if r['sequence_index']==4]
out['fundamental_repeat_change_hz']=float(np.mean(last)-np.mean(first))
out['continuity_scope']='No full continuity certification; zero-read messages alone do not establish dropped samples.'
(base/'analysis.json').write_text(json.dumps(out,indent=2)+'\n')
print(json.dumps({k:v for k,v in out.items() if k!='captures'},indent=2))
