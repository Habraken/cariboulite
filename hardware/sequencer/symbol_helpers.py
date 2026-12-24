import re,json,os
from pathlib import Path
D=Path(os.environ.get('KICAD_SYMBOL_DIR','/Applications/KiCad/KiCad.app/Contents/SharedSupport/symbols'))
def extract(lib,name):
 s=(D/(lib+'.kicad_sym')).read_text(); start=s.index('\n\t(symbol '+json.dumps(name)+'\n')+2
 toks=re.findall(r'"(?:\\.|[^"\\])*"|[()]|[^\s()]+',s[start:]); stack=[]
 for t in toks:
  if t=='(': stack.append([])
  elif t==')':
   a=stack.pop()
   if not stack:return a
   stack[-1].append(a)
  else:stack[-1].append(t)
def child(a,key):return next((x for x in a if isinstance(x,list) and x[0]==key),None)
def flat(lib,name):
 a=extract(lib,name); e=child(a,'extends')
 if e:
  b=flat(lib,json.loads(e[1])); old=json.loads(b[1]); b[1]=json.dumps(name)
  for x in b:
   if isinstance(x,list) and x[0]=='symbol':x[1]=json.dumps(json.loads(x[1]).replace(old+'_',name+'_',1))
  return b
 return a
