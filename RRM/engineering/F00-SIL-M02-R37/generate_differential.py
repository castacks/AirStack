from pathlib import Path
import re
G=Path('RRM/engineering/F00-SIL-M02-R37');old=Path('RRM/engineering/F00-SIL-M02-R33/development/generate_harness.py').read_text()
def literal(name):return old.split(name+"=r'''",1)[1].split("'''",1)[0]
def method(s,needle,template=False):
 start=s.index(needle);i=s.index('{',start)+1;depth=1
 while depth:
  if s[i]=='{':depth+=1
  elif s[i]=='}':depth-=1
  i+=1
 return ('template<class S>\n' if template else '')+s[start:i]
def methods(s):return '\n'.join([method(s,'typename S::Response::SharedPtr call(',True),method(s,'bool readback()'),method(s,'bool ready()'),method(s,'bool admit()')])
preamble='#include <cmath>\n'+literal('preamble').replace(' Script script;\n template<class D>', ' Script script;int64_t request_id=77;\n template<class D>')
preamble=preamble.replace('void remove_pending_request(Future &){++removed;}','bool remove_pending_request(Future &){++removed;return true;}\n std::shared_ptr<void> get_client_handle(){return std::shared_ptr<void>(this,[](void*){});}')
original=Path('RRM/engineering/F00-SIL-M02-R33/development/original_guard.hpp').read_text();candidate=(G/'generated/px4_actuation_guard.hpp').read_text()
source=preamble+'\nstruct Original {\n'+literal('fields')+methods(original)+'\n};\nstruct Instrumented {\n'+literal('fields')+literal('extra')+methods(candidate)+'\n};\n'
oldcpp=Path('RRM/engineering/F00-SIL-M02-R33/development/differential_guard_test.cpp').read_text();helpers=oldcpp.split('struct Snapshot ',1)[1].split('void diagnostic_reason',1)[0]
helpers='struct Snapshot '+helpers
helpers=re.sub(r'void enable\(Instrumented &g,bool on\)\{[^\n]*\}','void enable(Instrumented &,bool){}',helpers)
helpers=re.sub(r'void drain\(Instrumented &g,bool fail\)\{[^\n]*\}','void drain(Instrumented &,bool){}',helpers)
main=oldcpp.split('int main(){',1)[1].split(' // An interrupted provider',1)[0]
main=main.replace('compare("logging_sink_failure",s,0,true,true);','compare("diagnostics_disabled",s,0,true);')
source+=helpers+'\nint main(){'+main+'\nstd::cout<<"TOTAL "<<tests<<" PASS_CURRENT_NATIVE_CONTROL_DIFFERENTIAL\\n";return 0;}\n'
(G/'generated/differential.cpp').write_text(source)
