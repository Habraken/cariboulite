#!/usr/bin/env python3
"""Rebuild the connected, conventional-symbol KiCad starter (overwrites edits)."""
from pathlib import Path
import json,uuid,math,csv,re
from symbol_helpers import flat,child
P=Path(__file__).resolve().parent
uid=lambda:str(uuid.uuid4())
q=lambda s:json.dumps(str(s),ensure_ascii=False)
def sex(a):return '('+' '.join(sex(x) if isinstance(x,list) else x for x in a)+')'
def fx(z=1.27):return f'(effects (font (size {z} {z})))'
def mm(a):return round(a*1.27,4)
def pt(a):return f'{mm(a[0])} {mm(a[1])}'
ROOT=uid(); all_libs={}; bom={}; expected=[]
class Sheet:
 def __init__(self,name,title,paper='A4'):self.name=name;self.title=title;self.id=uid();self.paper=paper;self.items=[];self.libs={};self.pins={};self.powers=0
 def text(self,x,y,s,size=1.27):self.items.append(f'(text {q(s)} (at {pt((x,y))} 0) {fx(size)} (uuid {uid()}))')
 def wire(self,*points):
  for a,b in zip(points,points[1:]):
   if a!=b:self.items.append(f'(wire (pts (xy {pt(a)}) (xy {pt(b)})) (stroke (width 0) (type default)) (uuid {uid()}))')
 def dot(self,p):self.items.append(f'(junction (at {pt(p)}) (diameter 0) (color 0 0 0 0) (uuid {uid()}))')
 def label(self,p,name,global_=False):
  k='global_label' if global_ else 'label'; extra=' (shape passive)' if global_ else ''
  self.items.append(f'({k} {q(name)}{extra} (at {pt(p)} 0) (effects (font (size 1.27 1.27)) (justify left bottom)) (uuid {uid()}))')
 def comp(self,lib,ref,value,x,y,unit=1,angle=0,mirror=False,custom=None,fields=None):
  a=custom if custom else flat(*lib.split(':',1));a=json.loads(json.dumps(a))
  if lib.startswith('Transistor_FET:'):lib='Sequencer:'+lib.split(':')[1]
  a[1]=q(lib)
  self.libs[lib]=sex(a);all_libs[lib]=sex(a)
  pinlist=[]
  for sub in a:
   if not isinstance(sub,list) or sub[0]!='symbol':continue
   tail=json.loads(sub[1]).rsplit('_',2)
   if int(tail[-2]) not in (0,unit):continue
   for p in sub:
    if not isinstance(p,list) or p[0]!='pin':continue
    n=json.loads(child(p,'number')[1]);loc=child(p,'at');dx=float(loc[1])/1.27;dy=-float(loc[2])/1.27
    if mirror:dy=-dy
    t=math.radians(angle);dx,dy=dx*math.cos(t)+dy*math.sin(t),-dx*math.sin(t)+dy*math.cos(t)
    self.pins[ref,n]=(round(x+dx,4),round(y+dy,4));pinlist.append(n)
  fp=child(a,'property')
  footprint=''
  for z in a:
   if isinstance(z,list) and z[:2]==['property','"Footprint"']:footprint=json.loads(z[2])
  if ref not in bom and not ref.startswith('#'):bom[ref]=(value,footprint)
  offset=fields or ((0,-5),(0,5))
  props=''.join(f'(property {q(k)} {q(v)} (at {pt((x+off[0],y+off[1]))} {angle%180}) {('(effects (font (size 1 1)) hide)' if k=='Reference' and ref.startswith('#') else fx(1.0))})' for k,v,off in [('Reference',ref,offset[0]),('Value',value,offset[1])])
  self.items.append(f'''(symbol (lib_id {q(lib)}) (at {pt((x,y))} {angle}) {"(mirror x)" if mirror else ""} (unit {unit}) (in_bom yes) (on_board yes) (dnp no) (uuid {uid()}) {props}
  (property "Footprint" {q(footprint)} (at {pt((x,y))} 0) (effects (font (size 1 1)) hide))
  {''.join(f'(pin {q(n)} (uuid {uid()}))' for n in pinlist)}
  (instances (project "cariboulite-sequencer" (path "/{ROOT}/{self.id}" (reference {q(ref)}) (unit {unit})))))''')
  return {n:self.pins[ref,n] for n in pinlist}
 def pin(self,r,n):return self.pins[r,str(n)]
 def nc(self,r,n):self.items.append(f'(no_connect (at {pt(self.pin(r,n))}) (uuid {uid()}))')
 def power(self,p,name='GND'):
  # Standard ground drawing / global rail label; no artificial power drivers.
  x,y=p
  if name=='GND':
   self.powers+=1
   self.comp('power:GND',f'#PWR{ {"sequencer":1,"outputs":2,"power":3}[self.name]}{self.powers:03}','GND',x,y,fields=((0,0),(0,3)))
  else:self.wire(p,(x,y-3));self.label((x,y-3),name,True)
 def endnet(self,r,n,name,d=4,global_=False):
  a=self.pin(r,n);b=(a[0]+d,a[1]);self.wire(a,b);self.label(b,name,global_)
 def save(self):
  (P/(self.name+'.kicad_sch')).write_text(f'''(kicad_sch (version 20250114) (generator "eeschema") (uuid {self.id}) (paper {q(self.paper)})
  (title_block (title {q(self.title)}) (date "2026-12-22") (rev "0.3 DRAFT") (company "CaribouLite external sequencer") (comment 1 "Design starter: power blocks and startup inhibit unfinished"))
  (lib_symbols {''.join(self.libs.values())}) {''.join(self.items)})''')
 def resistor(self,r,val,x,y,h=False):return self.comp('Device:R',r,val,x,y,angle=90 if h else 0,fields=((0,-4),(0,4)) if h else ((5,-1),(7,1)))
 def cap(self,r,val,x,y):return self.comp('Device:C',r,val,x,y,fields=((5,-1),(7,1)))
 def gate(self,u,x,y):
  d=self.comp('74xx:74HC14','U2','74HC14',x,y,unit=u,fields=((0,-5),(0,5)))
  a,b=[('1','2'),('3','4'),('5','6'),('9','8'),('11','10'),('13','12')][u-1]
  return d | {'1':d[a], '2':d[b]}

s=Sheet('sequencer','Request isolation and timing')
s.text(116,12,'SEQUENCER: request → relays first → PA enable',2)
s.text(116,19,'Active-high 3.3 V request; slow PA assertion and slow relay release. Values are initial bench targets.',1.1)
j=s.comp('Connector_Generic:Conn_01x02','J2','PA request',16,40,angle=180,fields=((0,-7),(4,-11)))
r=s.resistor('R10','680R',35,40,True);o=s.comp('Isolator:PC817','U3','PC817 (CTR grade TBD)',57,42,fields=((0,-8),(0,8)))
s.wire(j['1'],r['1']);s.wire(r['2'],(45,40),o['1']);s.wire(j['2'],(24,38),(24,53),(48,53),(48,44),o['2'])
s.label((24,53),'GND_FPGA');s.text(31,60,'J6 pin 1 = request\nJ6 pin 9/10 = return',1.0)
r=s.comp('Device:R','R11','100k',27,46,fields=((-5,0),(-7,3)));s.wire(r['1'],(27,40));s.dot((27,40));s.wire(r['2'],(27,53));s.dot((27,53))
s.power(o['3']);r=s.resistor('R12','10k',75,30);s.power(r['1'],'+5V_SEQ');s.wire(r['2'],(75,40));s.wire(o['4'],(75,40),(84,40));s.dot((75,40));g=s.gate(1,90,40)
s.label((77,40),'REQUEST_N');s.wire(g['2'],(108,40),(108,68),(116,68));s.label((101,40),'TX_REQ')
s.wire((108,68),(108,112),(116,112));s.dot((108,68))
# Two recognizable RC networks, each followed by a pair of Schmitt inverters.
for row,R,C,D,fast,units,out in [(68,'R13','C10','D1','R14',(2,3),'PA_ON'),(112,'R15','C11','D2','R16',(4,5),'RELAYS_ON')]:
 r=s.resistor(R,'15k 1%',119,row,True);s.wire((116,row),r['1']);s.wire(r['2'],(139,row),(147,row))
 c=s.cap(C,'1uF',139,row+12);s.wire((139,row),c['1']);s.dot((139,row));s.power(c['2'])
 d=s.comp('Device:D',D,'1N4148W',133 if D=='D1' else 119,row-12,angle=0 if D=='D1' else 180,fields=((0,-4),(0,4)))
 rr=s.comp('Device:R',fast,'1k',119 if D=='D1' else 133,row-12,angle=270 if D=='D1' else 90,fields=((0,-4),(0,4)))
 if D=='D1':s.wire((108,row),(108,row-12),rr['2']);s.wire(rr['1'],d['1'])
 else:s.wire((108,row),(108,row-12),d['2']);s.wire(d['1'],rr['1'])
 s.dot((108,row));s.wire(d['2'] if D=='D1' else rr['2'],(139,row-12),(139,row));s.dot((139,row))
 a=s.gate(units[0],153,row);b=s.gate(units[1],177,row);s.wire(a['2'],b['1']);s.wire(b['2'],(200,row));s.label((200,row),out,True)
 s.label((141,row), 'PA_RC' if C=='C10' else 'RELAY_RC')
 # Intermediate inverter nodes remain directly wired, without redundant labels.
 s.text(171,row+17,'PA: delayed ON / fast OFF' if C=='C10' else 'Relays: fast ON / delayed OFF',1.1)
# Preserve names for the fast-path midpoint.
# Fast-path midpoints are directly wired; omit redundant net labels.
s.text(46,80,'INPUT ISOLATION\nKeep GND_FPGA separate\nfrom sequencer ground.',1.2)
s.text(64,112,'TIMING\n15k × 1uF = 15 ms RC.\nActual delay depends on\nSchmitt thresholds and\ncapacitor history.',1.2)
u=s.comp('74xx:74HC14','U2','74HC14',43,140,unit=7,fields=((-11,0),(-13,4)));s.power(u['14'],'+5V_SEQ');s.power(u['7'])
c=s.cap('C12','100n',65,140);s.power(c['1'],'+5V_SEQ');s.power(c['2'])
s.text(166,33,'Before RF use: qualify delay tolerances, rapid re-keying,\nrelay release/bounce, startup and brownout behavior.\nNo guaranteed startup inhibit or watchdog is implemented.',1.1)

out=Sheet('outputs','PA enable and relay drivers')
out.text(115,12,'OUTPUT DRIVERS',2)
out.text(115,19,'EME178 rev.2: 12 V / 1.2 A supply; active-high 5 V enable. Relay coils and flyback diodes are off-board.',1.1)
g=out.gate(6,43,43);out.wire((22,43),g['13']);out.label((22,43),'PA_ON',True)
r=out.resistor('R24','100R',66,43,True);out.wire(g['12'],r['1']);out.label((53,43),'PA_OFF')
f=out.comp('Transistor_FET:BSS84','Q3','BSS84 (onsemi)',96,43,mirror=True,fields=((8,-1),(15,3)))
out.wire(r['2'],f['1']);out.label((77,43),'PA_EN_GATE');out.power(f['2'],'+5V_SEQ')
r=out.comp('Device:R','R25','100k',80,30,angle=180,fields=((5,-1),(7,1)));out.wire(r['1'],(80,43));out.dot((80,43));out.power(r['2'],'+5V_SEQ')
j=out.comp('Connector_Generic:Conn_01x02','J4','PA enable / ground',173,47,fields=((0,-6),(0,8)))
out.wire(f['3'],(119,47),j['1']);out.label((127,47),'PA_ENABLE_5V')
r=out.resistor('R26','10k',119,57);out.wire((119,47),r['1']);out.dot((119,47));out.power(r['2']);out.power(j['2'])
out.text(168,72,'J4.1 → EME178 PA-enable pad\nJ4.2 → PA ground\nQ3 switches the enable input only.\nVerify enable-pad current and voltage drop.',1.1)
for idx,y in enumerate([99,132]):
 n=idx+1;rr=out.resistor(f'R{20+idx*2}','100R',55,y,True);out.wire((24,y),rr['1']);out.label((24,y),'RELAYS_ON',True)
 f=out.comp('Transistor_FET:2N7002',f'Q{n}','2N7002',96,y,fields=((9,-2),(10,2)));out.wire(rr['2'],f['1']);out.label((73,y),f'GATE{n}')
 r=out.resistor(f'R{21+idx*2}','100k',77,y+10);out.wire((77,y),r['1']);out.dot((77,y));out.power(r['2']);out.power(f['2'])
 out.wire(f['3'],(98,y-12),(143,y-12));out.label((112,y-12),f'RELAY{n}_LOW')
j=out.comp('Connector_Generic:Conn_01x04','J3','OFF-BOARD COILS',183,108,fields=((0,-9),(0,10)))
out.endnet('J3','1','+5V_SEQ',-10,True);out.wire((143,87),(150,87),(150,108),j['2']);out.endnet('J3','3','+5V_SEQ',-10,True);out.wire((143,120),(155,120),(155,112),j['4'])
out.text(43,118,'Off-board coils: 5 V / 178 ohm.\nDiode cathode → +5 V.\nDiode anode → coil low side.\nAllow for release and contact bounce.',1.1)

def custom_symbol(name,pins,box=(-16,28,16,-44)):
 # pins: number, name, x, y (symbol units), orientation, electrical type
 def parse(text):
  stack=[]
  for t in re.findall(r'"(?:\\.|[^"\\])*"|[()]|[^\s()]+',text):
   if t=='(':stack.append([])
   elif t==')':
    z=stack.pop()
    if not stack:return z
    stack[-1].append(z)
   else:stack[-1].append(t)
 a,b,c,d=box
 pp=''.join(f'(pin {typ} line (at {mm(x)} {mm(y)} {ang}) (length 5.08) (name {q(nm)} {fx(1.0)}) (number {q(num)} {fx(1.0)}))' for num,nm,x,y,ang,typ in pins)
 return parse(f'''(symbol {q(name)} (pin_names (offset 1.016)) (in_bom yes) (on_board yes)
 (property "Reference" "U" (at 0 0 0) {fx()}) (property "Value" {q(name)} (at 0 0 0) {fx()})
 (symbol {q(name+'_0_1')} (rectangle (start {mm(a)} {mm(b)}) (end {mm(c)} {mm(d)}) (stroke (width .254) (type default)) (fill (type background))))
 (symbol {q(name+'_1_1')} {pp}))''')
p=Sheet('power','USB-C PD supply and configuration','A3')
p.text(164,12,'USB-C PD POWER: 12 V / 2 A REQUEST',2)
p.text(164,19,'EME178 rev.2 load: 12 V / 1.2 A. X1 / X2 / X3 are unfinished design blocks, not fitted components.',1.2)
j=p.comp('Connector:USB_C_Receptacle_USB2.0_16P','J1','USB-C power input',28,64,fields=((-5,-23),(-3,-19)))
for n in ['A6','B6','A7','B7','A8','B8']:p.nc('J1',n)
p.power(j['A1']);r=p.resistor('R8','0R / shield TBD',22,94);p.wire(j['SH'],r['1']);p.power(r['2']);p.label((22,86),'SHIELD')
pp=[('18','VBUS_IN',-20,22,0,'power_in'),('15','CC1',-20,12,0,'bidirectional'),('14','CC2',-20,10,0,'bidirectional'),('23','VDDD',-20,2,0,'power_out'),('24','VCCD',-20,-6,0,'power_out'),('19','GND',-20,-14,0,'power_in'),('22','VSS',-20,-18,0,'power_in'),('25','EPAD',-20,-22,0,'passive'),('3','VBUS_FET_EN',20,22,180,'output'),('11','VDC_OUT',20,14,180,'input'),('9','FAULT',20,6,180,'output'),('10','FLIP',20,-2,180,'open_collector'),('1','VBUS_MIN',-15,-48,90,'input'),('2','VBUS_MAX',-5,-48,90,'input'),('5','ISNK_COARSE',5,-48,90,'input'),('6','ISNK_FINE',15,-48,90,'input')]
for i,(num,nm,typ) in enumerate([('4','SAFE_PWR_EN','output'),('7','HPI_INT','open_collector'),('8','GPIO_1','bidirectional'),('12','HPI_SDA','bidirectional'),('13','HPI_SCL','bidirectional'),('16','D-','passive'),('17','D+','passive'),('20','DNU1','passive'),('21','DNU2','passive')]):pp.append((num,nm,20,-6-i*4,180,typ))
u=p.comp('Sequencer:CYPD3177','U1','CYPD3177-24LQXQ',105,68,custom=custom_symbol('CYPD3177',pp),fields=((0,-31),(0,-27)))
for num in ['4','7','8','12','13','16','17','20','21']:p.nc('U1',num)
p.wire(j['A5'],u['15']);p.wire(j['B5'],u['14'])
p.label((58,56),'CC1');p.label((58,58),'CC2')
p.wire(j['A4'],(55,52),(55,46),u['18']);p.label((59,46),'VBUS_RAW')
c=p.cap('C1','1u / 35V',55,65);p.wire((55,52),c['1']);p.dot((55,52));p.power(c['2'])
for n,net in [('23','PD_3V3'),('24','PD_1V8')]:p.endnet('U1',n,net,-10)
for n in ['19','22','25']:p.wire(u[n],(78,u[n][1]))
p.wire((78,82),(78,86),(78,90));p.dot((78,86));p.power((78,90))
p.endnet('U1','1','SET_VMIN',-5);p.endnet('U1','2','SET_VMAX',0+4);p.endnet('U1','5','SET_ICOARSE',5);p.power(u['6'])
p.endnet('U1','11','+12V_PD',10)
t=p.comp('Connector:TestPoint','TP1','PD fault',144,62,fields=((0,-7),(0,4)));p.wire(u['9'],t['1']);p.label((129,62),'PD_FAULT')
r=p.resistor('R7','49.9k',145,78);p.wire(u['10'],(133,70),(133,86),(145,86),r['2']);p.label((127,70),'PD_FLIP');p.wire(r['1'],(145,72));p.label((145,72),'PD_3V3')
x=custom_symbol('PowerPath',[('1','INPUT',-16,0,0,'passive'),('2','GATE',0,-10,90,'passive'),('3','OUTPUT',16,0,180,'passive')],(-12,6,12,-6))
f=p.comp('Sequencer:PowerPath','X1','PFET PATH - TBD',190,38,custom=x,fields=((0,-10),(0,-7)))
p.wire((55,46),(55,30),(164,30),(164,38),f['1']);p.dot((55,46))
p.wire(u['3'],(154,46),(154,55),(190,55),f['2']);p.label((157,55),'PD_FET_GATE')
x=custom_symbol('Protection',[('1','IN',-12,0,0,'passive'),('2','OUT',12,0,180,'passive')],(-8,6,8,-6))
f2=p.comp('Sequencer:Protection','X2','FUSE / LIMIT - TBD',257,38,custom=x,fields=((0,-10),(0,-7)))
p.wire(f['3'],f2['1']);p.label((213,38),'+12V_PD')
j=p.comp('Connector_Generic:Conn_01x02','J5','12 V to PA / 1.2 A',307,38,fields=((0,-8),(-4,10)))
p.wire(f2['2'],j['1']);p.label((281,38),'+12V_PA');p.power(j['2'])
c=p.cap('C6','Bulk TBD / ≥25V',285,60);p.wire((285,38),c['1']);p.dot((285,38));p.power(c['2'])
p.text(217,70,'X1: implement back-to-back PFETs\nand gate/soft-start network from CY4533.\nX2: select fuse/current protection for PA.\nNo raw-VBUS bypass to the PA.',1.2)
x=custom_symbol('Buck',[('1','IN',-16,0,0,'power_in'),('2','GND',0,-10,90,'power_in'),('3','5V',16,0,180,'power_out')],(-12,6,12,-6))
f=p.comp('Sequencer:Buck','X3','BUCK - TBD',222,102,custom=x,fields=((0,-10),(0,-7)));p.endnet('X3','1','+12V_PD',-12);p.power(f['2']);p.endnet('X3','3','+5V_SEQ',15,True)
c=p.cap('C7','10u / 10V',260,116);p.wire((238,102),(260,102),c['1']);p.dot((248,102));p.power(c['2'])
p.text(288,99,'5 V / 0.5 A target\nComplete converter circuit\nand layout still required.',1.15)
p.text(85,132,'PD VOLTAGE / CURRENT SELECTION',1.7)
# Connected resistor-divider bank with a shared rail and common ground.
p.wire((31,142),(127,142));p.label((31,142),'PD_3V3')
for x,ra,rb,net,title in [(43,'R1','R2','SET_VMIN','12 V minimum'),(85,'R3','R4','SET_VMAX','12 V maximum'),(127,'R5','R6','SET_ICOARSE','2 A request')]:
 a=p.resistor(ra,'5.1k 1%',x,149);b=p.resistor(rb,'2.4k 1%',x,163)
 p.wire((x,142),a['1']);p.dot((x,142));p.wire(a['2'],(x,156),b['1']);p.wire((x,156),(x+11,156));p.label((x+11,156),net);p.dot((x,156));p.wire(b['2'],(x,173));p.dot((x,173));p.text(x,181,title,1.15)
p.wire((43,173),(85,173),(127,173));p.power((85,173))
p.text(245,135,'CONTROLLER DECOUPLING',1.7)
p.wire((191,144),(261,144));p.label((191,144),'PD_3V3')
for x,ref,val in [(201,'C2','1u'),(231,'C3','100n'),(261,'C4','100n')]:
 c=p.cap(ref,val,x,153);p.wire((x,144),c['1']);p.dot((x,144));p.wire(c['2'],(x,165));p.dot((x,165))
p.wire((201,165),(231,165),(261,165));p.power((231,165))
c=p.cap('C5','1u',285,185);p.wire(c['1'],(285,177));p.label((285,177),'PD_1V8');p.power(c['2'])
p.text(120,202,'12 V must be offered by the USB-C source; CYPD3177 negotiates voltage, it does not convert it.\nCC Rd is internal. Current settings request a contract; they do not enforce a load current limit.\nBefore build: complete X1/X2/X3, footprints, ESD, inrush, protection and power-valid inhibition.',1.2)
for sh in [s,out,p]:sh.save()
root_items=[]
for i,sh in enumerate([p,s,out]):
 y=35+i*36
 root_items.append(f'''(sheet (at {pt((25,y))}) (size {pt((150,20))}) (fields_autoplaced yes) (stroke (width .1524) (type solid)) (fill (color 0 0 0 0)) (uuid {sh.id})
 (property "Sheetname" {q(sh.title)} (at {pt((25,y-1))} 0) (effects (font (size 1.27 1.27)) (justify left bottom)))
 (property "Sheetfile" {q(sh.name+'.kicad_sch')} (at {pt((25,y+21))} 0) (effects (font (size 1.27 1.27)) (justify left top)))
 (instances (project "cariboulite-sequencer" (path "/{ROOT}" (page "{i+2}")))))''')
root_items.append(f'(text "CONNECTED DESIGN STARTER — REVISION 0.3\\nConventional KiCad symbols; wired circuits grouped by function.\\nPower path blocks and startup inhibit remain unfinished. See README.md." (at {pt((115,17))} 0) {fx(1.27)} (uuid {uid()}))')
(P/'cariboulite-sequencer.kicad_sch').write_text(f'(kicad_sch (version 20250114) (generator "eeschema") (uuid {ROOT}) (paper "A4") (title_block (title "CaribouLite external PA / relay sequencer") (rev "0.3 DRAFT")) (lib_symbols) '+''.join(root_items)+')')
# Local library ships all used standard symbols, flattened for portability.
local=[]
for lib,a in all_libs.items():
 name=lib.split(':')[1];local.append(a.replace('(symbol '+q(lib),'(symbol '+q(name),1))
(P/'Sequencer.kicad_sym').write_text('(kicad_symbol_lib (version 20241209) (generator "kicad_symbol_editor") '+''.join(local)+')')
# Standard library IDs stay standard; custom symbols use this project library.
(P/'sym-lib-table').write_text('(sym_lib_table (version 7) (lib (name "Sequencer") (type "KiCad") (uri "${KIPRJMOD}/Sequencer.kicad_sym") (options "") (descr "Local PD and unfinished power blocks")))')
with (P/'starter-bom.csv').open('w') as f:
 w=csv.writer(f);w.writerow(['Reference','Value / candidate','Footprint (unverified)']);w.writerows((r,*v) for r,v in sorted(bom.items()))
