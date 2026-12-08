"""Install removable diagnostic hooks in an isolated runtime; verify semantic AST preservation."""
import ast,hashlib,json,os
from pathlib import Path
ROOT=Path('/home/misys/forza_ws/race_stack')
PF='install/particle_filter/lib/python3.10/site-packages/particle_filter/particle_filter.py'
SPEED='install/state_estimation/lib/python3.10/site-packages/state_estimation/speed_estimator.py'
def is_probe(node):
 if isinstance(node,ast.Assign):return any(isinstance(t,ast.Attribute) and t.attr.startswith('_probe_') for t in node.targets)
 if isinstance(node,ast.Expr) and isinstance(node.value,ast.Call):
  f=node.value.func
  return isinstance(f,ast.Attribute) and f.attr=='_probe_event' or isinstance(f,ast.Name) and f.id in ('instrument','instrument_speed')
 return isinstance(node,ast.ImportFrom) and node.module=='pf_probe'
class Strip(ast.NodeTransformer):
 def visit(self,node):return None if is_probe(node) else super().visit(node)
class Hooks(ast.NodeTransformer):
 def __init__(self,role):self.role=role;self.method=None;self.count=0
 def visit_FunctionDef(self,node):
  prior=self.method;self.method=node.name;self.generic_visit(node);self.method=prior;return node
 def visit_Assign(self,node):
  if self.role=='pf' and self.method=='MCL' and any(isinstance(t,ast.Name) and t.id=='proposal_indices' for t in node.targets):
   self.count+=1;return [node,ast.parse("self._probe_event('resample')").body[0]]
  return node
 def visit_Expr(self,node):
  if self.role=='pf' and self.method=='MCL' and isinstance(node.value,ast.Call) and isinstance(node.value.func,ast.Attribute) and node.value.func.attr=='fill':
   self.count+=1;return [node,ast.parse("self._probe_event('uniform_reset')").body[0]]
  return node
 def visit_AugAssign(self,node):
  if self.role=='speed' and self.method=='tick' and isinstance(node.target,ast.Attribute) and node.target.attr=='speed':
   name='self._probe_correction = step' if isinstance(node.value,ast.Name) and node.value.id=='step' else 'self._probe_base = self.speed'
   self.count+=1;return [node,ast.parse(name).body[0]]
  return node

def transform(source,role):
 original=ast.parse(source);tree=ast.parse(source);h=Hooks(role);tree=h.visit(tree)
 assert h.count==2,(role,h.count)
 cls='ParticleFiler' if role=='pf' else 'SpeedEstimator';fn='instrument' if role=='pf' else 'instrument_speed'
 idx=next(i for i,x in enumerate(tree.body) if isinstance(x,ast.FunctionDef) and x.name=='main')
 tree.body[idx:idx]=ast.parse(f'from pf_probe import {fn}\n{fn}({cls})').body
 patched=ast.unparse(ast.fix_missing_locations(tree))+'\n'
 assert ast.dump(Strip().visit(ast.parse(patched)))==ast.dump(original),'original AST changed'
 return patched

def main():
 assert os.environ.get('ADP_FINAL_TEST_ONLY')=='1','test-only opt-in required'
 dest=Path('/repair/instrumentation');dest.mkdir(exist_ok=True);fingerprints={}
 for role,rel,expected in [('pf',PF,'3cb9be6d38fb6b77723eb58d5da66c58fea08cb9210c0f5e712a36ba5f261fa0'),('speed',SPEED,'aa9be38ce6ab88a9075ecf96ef75a5e3d1104be7530819938e3d053dc82a958e')]:
  p=ROOT/rel;raw=p.read_bytes();sha=hashlib.sha256(raw).hexdigest();assert sha==expected,(role,sha)
  backup=dest/(role+'-original.py')
  if not backup.exists():backup.write_bytes(raw)
  else:assert backup.read_bytes()==raw
  patched=transform(raw.decode(),role);p.write_text(patched)
  fingerprints[role]={'original_sha256':sha,'instrumented_sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'original_ast_preserved':True}
 (dest/'fingerprints.json').write_text(json.dumps(fingerprints,indent=2)+'\n');print(json.dumps(fingerprints))
if __name__=='__main__':main()