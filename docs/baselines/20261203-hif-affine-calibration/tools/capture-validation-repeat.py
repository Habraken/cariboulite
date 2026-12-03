#!/usr/bin/env python3
"""Capture the reconstructed CaribouLite #2's external reference at two RX tunings.
Run as root after stopping radio applications. RX only; no EEPROM writes.
Uses the repository's existing menu-14 capture harness.
"""
import datetime,json,os,pathlib,subprocess,sys,pwd,argparse,hashlib
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--reference-mhz',type=float,default=160.7)
args=parser.parse_args()
reference=args.reference_mhz
root=pathlib.Path('/home/pi/src/cariboulite')
expected='36b67ac4-b313-4369-99bd-4b3e09caabfa'
actual=pathlib.Path('/proc/device-tree/hat/uuid').read_bytes().rstrip(b'\0').decode()
if actual!=expected:raise SystemExit('Wrong board UUID: '+actual)
if os.geteuid()!=0:raise SystemExit('Run this helper with sudo.')
busy=[]
for proc in pathlib.Path('/proc').iterdir():
 if not proc.name.isdigit():continue
 try:a=(proc/'cmdline').read_bytes().split(b'\0')
 except OSError:continue
 if a and any(n in a[0] for n in [b'cariboulite_radio_backend',b'cariboulite_test_app',b'SoapySDRServer',b'fpgacomm',b'caribou_programmer']):busy.append(proc.name)
if busy:raise SystemExit('Stop the existing radio backend/test application first (PID '+','.join(busy)+').')
# Menu 14 initializes audio pipelines even for raw, receive-only IQ capture.
# Loading the virtual ALSA card does not connect it to physical audio devices.
subprocess.run(['/usr/sbin/modprobe','snd-aloop'],check=True)
if not any(p.name.startswith('Loopback') for p in pathlib.Path('/proc/asound').iterdir()):
 raise SystemExit('ALSA Loopback card unavailable after loading snd-aloop.')
app=root/'build/cariboulite_test_app'
library=root/'build/libcariboulite.so'
expected_hashes={app:'9caf0859f1fb14e886e0d3903f53a0f906db309d91fb8388b569cd2aff14c6be',library:'a5ee4912cb8b79cced432aeea90ceaa358bd0f7d27304ca977ef61ab58293c28'}
for artifact,digest in expected_hashes.items():
 if hashlib.sha256(artifact.read_bytes()).hexdigest()!=digest:
  raise SystemExit('Build differs from the verified 312a84c build: '+str(artifact))
base=root/'build/frequency-calibration-20261203';base.mkdir(exist_ok=True)
# Recover ownership skipped when the preceding sweep exited early.
previous=base/'reconstruction2-affine-validation-20261203T202342Z'
owner=pwd.getpwnam('pi')
for item in previous.rglob('*'):
 if not item.is_symlink():os.chown(item,owner.pw_uid,owner.pw_gid)
os.chown(previous,owner.pw_uid,owner.pw_gid)
run=base/datetime.datetime.now(datetime.timezone.utc).strftime('reconstruction2-affine-validation-repeat-%Y%m%dT%H%M%SZ');run.mkdir(exist_ok=False)
manifest={'board_uuid':actual,'reference_hz':reference*1000000,'nominal_attenuation_db':60,'purpose':'Provisional RX frequency-error measurement; no calibration applied','reference_quality':'User reports GPSDO ready; source 160.7 MHz; GNSS validity not independently logged during capture','software_commit':'312a84c258fa1e63ff8692135e86f148b8826cc2','binary_sha256':{str(k):v for k,v in expected_hashes.items()},'captures':[]}
manifest['source_fundamental_hz']=160700000
manifest['continuation_of']='reconstruction2-affine-validation-20261203T202342Z'
manifest['repeat_timing_note']='Final fundamental delayed by disk-space recovery; use actual capture times.'
manifest['purpose']='Validate provisional affine coefficients using corrected RX requests; no persistent calibration'
manifest['applied_indicated_error_fit']={'intercept_hz': 278.4004468204509, 'slope_ppm': 1.018542574236873, 'rms_residual_hz': 6.54144259630494, 'max_abs_residual_hz': 16.615967818550075, 'residuals_hz': [2.8904798914306298, 1.8980258599207218, 16.615967818550075, -6.326567723662265, -2.271630388525864, 1.6206109045449466, 1.8273792641816726, -4.823025503386361, -5.4840052436478, -5.947234879405755]}
manifest['analysis_instruction']='Corrected indicated-source error is target_hz + IQ_carrier_hz - reference_hz; account for nominal readback minus commanded_hz quantization separately.'
for index,order in enumerate([1],start=4):
 for detune in [10000]:
  target_hz=160700000*order+detune
  frequency=((target_hz+278.4004468204509)/(1-1.018542574236873*1e-6))/1e6
  label=f'rx{index}-h{order}-plus{detune}'
  # Remaining loop body is indented below.

  start=datetime.datetime.now(datetime.timezone.utc)+datetime.timedelta(seconds=75);stop=start+datetime.timedelta(seconds=15)
  out=run/label
  args=[sys.executable,str(root/'build/cariboulite-reference-20261202/tools/scheduled_menu14_iq.py'),'--start',start.isoformat(),'--stop',stop.isoformat(),'--frequency-mhz',str(frequency),'--radio','hif','--app',str(app),'--sample-rate','1000000','--output',str(out)]
  print('Preparing',label,'; capture starts in 75 seconds and lasts 15 seconds.',flush=True)
  env=dict(os.environ,LD_LIBRARY_PATH=str(root/'build'),GIT_CONFIG_COUNT='1',GIT_CONFIG_KEY_0='safe.directory',GIT_CONFIG_VALUE_0=str(root))
  r=subprocess.run(args,cwd=root,env=env)
  if r.returncode:raise SystemExit('Capture failed; inspect '+str(out))
  metadata=json.loads((out/'metadata.json').read_text());assert metadata['status']=='complete'
  manifest['captures'].append({'target_hz':target_hz,'commanded_hz':frequency*1e6,'reference_hz':160700000*order,'harmonic_order':order,'sequence_index':index,'receiver_hz':round(frequency*1000000),'directory':str(out),'metadata':metadata})
  (run/'reference.json').write_text(json.dumps(manifest,indent=2)+'\n')
owner=pwd.getpwnam('pi')
for item in run.rglob('*'):
 if not item.is_symlink():os.chown(item,owner.pw_uid,owner.pw_gid)
os.chown(run,owner.pw_uid,owner.pw_gid)
print('Finished. Capture directory:',run,flush=True)
print('Leave the generator connected and report this directory to Codex. Radio is stopped.',flush=True)
