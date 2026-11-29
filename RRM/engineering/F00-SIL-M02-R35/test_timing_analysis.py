"""Causal attribution fixtures, not a guard behavioral correction qualification."""
import unittest
from timing_analysis import localize,BUDGET_NS

class TimingEvidenceTests(unittest.TestCase):
    def rows(self,items,guid='a',clock='host-monotonic'):
        return [dict(run='run1',client_guid=guid,sequence=11,clock=clock,stage=k,ns=v*1_000_000) for k,v in items]
    def check(self,items,want):self.assertEqual(localize(self.rows(items),('run1','a',11),BUDGET_NS),want)
    def test_absence_is_unknown(self):self.assertEqual(localize([],('run1','a',11),BUDGET_NS),'UNOBSERVED')
    def test_send_only_is_not_server_nonarrival(self):self.check([('C_SEND_END',0)],'INSUFFICIENT_MATCHED_TIMING')
    def test_sequence_collision_other_client(self):self.assertEqual(localize(self.rows([('S_TAKE_END',300)],guid='b'),('run1','a',11),BUDGET_NS),'UNOBSERVED')
    def test_previous_process_same_client_sequence(self):self.assertEqual(localize(self.rows([('S_TAKE_END',300)]),('run2','a',11),BUDGET_NS),'UNOBSERVED')
    def test_clock_mismatch(self):self.assertEqual(localize(self.rows([('S_TAKE_END',300)],clock='ROS_SIM'),('run1','a',11),BUDGET_NS),'CLOCK_DOMAIN_UNVERIFIED')
    def test_delayed_request_bucket_not_transport_alone(self):self.check([('C_SEND_END',1),('S_TAKE_END',300)],'REQUEST_DELIVERY_OR_SERVER_TAKE_SCHEDULING')
    def test_long_server_callback(self):self.check([('S_TAKE_END',1),('S_CALLBACK_BEGIN',2),('S_CALLBACK_END',302)],'SERVER_CALLBACK_DURATION_GT_250MS')
    def test_server_completion_after_deadline(self):self.check([('S_TAKE_END',1),('S_SEND_END',300)],'SERVER_AFTER_TAKE_PATH_CROSSES_DEADLINE')
    def test_response_bucket_not_transport_alone(self):self.check([('S_SEND_END',2),('C_TAKE_END',300)],'RESPONSE_DELIVERY_OR_CLIENT_TAKE_SCHEDULING')
    def test_future_after_early_client_take(self):self.check([('C_TAKE_END',240),('C_PROMISE_SET',270)],'NATIVE_POST_TAKE_FUTURE_DELAY')
    def test_reordered_export_not_response_reordering(self):self.check([('C_TAKE_END',300),('S_SEND_END',2)],'RESPONSE_DELIVERY_OR_CLIENT_TAKE_SCHEDULING')
    def test_impossible_order_rejected(self):
        with self.assertRaisesRegex(ValueError,'ORDER'):self.check([('S_SEND_BEGIN',10),('C_TAKE_END',9)],'unused')
    def test_duplicate_phase_rejected(self):
        with self.assertRaisesRegex(ValueError,'DUPLICATE'):self.check([('C_TAKE_END',10),('C_TAKE_END',11)],'unused')
    def test_remote_take_can_precede_local_send_return(self):self.check([('C_SEND_BEGIN',0),('C_SEND_END',20),('S_TAKE_END',10)],'INSUFFICIENT_MATCHED_TIMING')
    def test_fast_server_does_not_prove_client_success(self):self.check([('S_TAKE_END',1),('S_CALLBACK_BEGIN',2),('S_CALLBACK_END',3),('S_SEND_END',4)],'INSUFFICIENT_MATCHED_TIMING')

if __name__=='__main__':unittest.main(verbosity=2)
