"""Generate only isolated candidate sources; never touches operational paths."""
from pathlib import Path
import re,json,hashlib,argparse
p=argparse.ArgumentParser();p.add_argument('--installed-client',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
R=Path('RRM/engineering/F00-SIL-M02-R33/development');s=(R/'px4_actuation_guard.hpp').read_text()
s=re.sub(r'  // R33_DIAG_SETUP_BEGIN.*?  // R33_DIAG_SETUP_END\n','',s,flags=re.S)
s=re.sub(r'  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr trace_pub_;.*?  static int64_t trace_now\(\)', '  static int64_t trace_now()',s,flags=re.S)
s=s.replace('    auto future = client->async_send_request(request);','''    auto future = client->async_send_request(request);
    // R37_DIAG_BEGIN
    const auto *rrm_handle=client->get_client_handle().get();
    rrm_native_event(RRM_ASYNC_RETURN,rrm_handle,future.request_id,trace_id,0,0,0,0);
    // R37_DIAG_END''')
s=s.replace('    if (future.wait_for(std::chrono::milliseconds(250)) != std::future_status::ready) {','''    // R37_DIAG_BEGIN
    rrm_native_event(RRM_WAIT_BEGIN,rrm_handle,future.request_id,trace_id,0,250000000,0,0);
    // R37_DIAG_END
    const auto rrm_wait_result=future.wait_for(std::chrono::milliseconds(250));
    // R37_DIAG_BEGIN
    rrm_native_event(RRM_WAIT_END,rrm_handle,future.request_id,trace_id,rrm_wait_result==std::future_status::ready?1:0,0,0,0);
    // R37_DIAG_END
    if (rrm_wait_result != std::future_status::ready) {''')
s=s.replace('      client->remove_pending_request(future);','''      const bool rrm_removed=client->remove_pending_request(future);
      // R37_DIAG_BEGIN
      rrm_native_event(RRM_REMOVE,rrm_handle,future.request_id,trace_id,rrm_removed?1:0,0,0,0);
      // R37_DIAG_END''')
s=s.replace('          auto response = call<Set>(set_, request, true);','''          // R37_DIAG_BEGIN
          const auto trace_id=trace_.begin(trace_now(),2);
          // R37_DIAG_END
          auto response = call<Set>(set_, request, true,trace_id);
          // R37_DIAG_BEGIN
          rrm_native_event(RRM_STARTUP_RESULT,set_->get_client_handle().get(),0,trace_id,response?1:0,response?response->results.size():-1,response&&response->results.size()==1?response->results[0].successful:-1,0);
          // R37_DIAG_END''')
a.output.mkdir(parents=True,exist_ok=True);(a.output/'px4_actuation_guard.hpp').write_text(s)
# Prove all original control tokens remain identical after diagnostic removal and
# single-evaluation temporary normalization. No predicate/timeout normalization.
def tokens(t):return re.findall(r'"(?:\\.|[^"\\])*"|\w+|[^\s]',re.sub(r'//[^\n]*|/\*.*?\*/','',t,flags=re.S))
t=s
for prefix in ('R33','R37'):
 for group in ('FIELDS_', ''):t=re.sub(r'\s*// '+prefix+'_DIAG_'+group+r'BEGIN.*?// '+prefix+'_DIAG_'+group+'END','',t,flags=re.S)
t=t.replace('#include <cstdlib>\n','').replace('#include "readback_trace.hpp"\n','').replace('bool grounded_write = false, uint64_t trace_id = 0)','bool grounded_write = false)')
t=t.replace('call<Get>(get_, request, false, trace_id)','call<Get>(get_, request)').replace('call<Set>(set_, request, true,trace_id)','call<Set>(set_, request, true)')
t=t.replace('const bool rrm_removed=client->remove_pending_request(future);','client->remove_pending_request(future);')
t=t.replace('    const auto rrm_wait_result=future.wait_for(std::chrono::milliseconds(250));','').replace('if (rrm_wait_result != std::future_status::ready)','if (future.wait_for(std::chrono::milliseconds(250)) != std::future_status::ready)')
t=re.sub(r'const bool result = (initialized_.*?milliseconds\(500\));\s*return result;',r'return \1;',t,flags=re.S)
t=re.sub(r'const bool result=readback\(\);\s*return result;','return readback();',t)
original=(R/'original_guard.hpp').read_text();assert tokens(t)==tokens(original),'GUARD_CONTROL_TOKEN_MISMATCH'
# Instrument the actually instantiated Jazzy client template only in isolated build.
c=a.installed_client.read_text();original_client=c
c=c.replace('#include "rcl/service_introspection.h"','#include "rcl/service_introspection.h"\n#include "matched.h"')
needle='''    optional_pending_request = this->get_and_erase_pending_request(request_header->sequence_number);'''
c=c.replace('    std::optional<CallbackInfoVariant>\n'+needle,'''    rrm_client_event(RRM_HANDLE_ENTER,this->get_client_handle().get(),request_header->sequence_number,0);
    std::optional<CallbackInfoVariant>
'''+needle+'''
    rrm_client_event(RRM_PENDING_FOUND,this->get_client_handle().get(),request_header->sequence_number,optional_pending_request?1:0);''')
c=c.replace('''    if (!optional_pending_request) {
      return;''','''    if (!optional_pending_request) {
      rrm_client_event(RRM_UNMATCHED_RESPONSE,this->get_client_handle().get(),request_header->sequence_number,0);
      return;''')
# Bracket only the Promise branch used by the unchanged guard's no-callback Get/Set.
needle='''      promise.set_value(std::move(typed_response));'''
assert c.count(needle)==2
pos=c.index(needle);c=c[:pos]+'''      rrm_client_event(RRM_PROMISE_BEFORE,this->get_client_handle().get(),request_header->sequence_number,0);
'''+c[pos:pos+len(needle)]+'''
      rrm_client_event(RRM_PROMISE_AFTER,this->get_client_handle().get(),request_header->sequence_number,0);'''+c[pos+len(needle):]
projection='\n'.join(line for line in c.splitlines() if 'rrm_client_event(' not in line and '#include "matched.h"' not in line)+'\n'
assert tokens(projection)==tokens(original_client),'CLIENT_CONTROL_TOKEN_MISMATCH'
(a.output/'shadow/rclcpp').mkdir(parents=True,exist_ok=True);(a.output/'shadow/rclcpp/client.hpp').write_text(c)
(a.output/'CONTROL_PROJECTION.json').write_text(json.dumps(dict(guard='EXACT_ORIGINAL_CONTROL_TOKENS',client='EXACT_INSTALLED_CLIENT_CONTROL_TOKENS',guard_original_sha256=hashlib.sha256(original.encode()).hexdigest(),candidate_sha256=hashlib.sha256(s.encode()).hexdigest(),client_original_sha256=hashlib.sha256(original_client.encode()).hexdigest(),client_candidate_sha256=hashlib.sha256(c.encode()).hexdigest(),qualification='Source tokens and fixtures; observer timing is characterized, not claimed zero'),indent=2)+'\n')
