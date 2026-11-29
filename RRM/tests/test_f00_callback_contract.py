"""Execute extracted installed Jazzy executor code with fake handles only."""
import asyncio
import json
from pathlib import Path
from types import SimpleNamespace
import unittest

import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from f00_sil_observer import callback_metadata

EVIDENCE=Path(__file__).resolve().parents[1]/'evidence/F00-SIL-M02-R8'

class InstalledCallbackContractTests(unittest.TestCase):
    def test_installed_executor_forwards_dictionary_without_gid(self):
        fields=json.loads((EVIDENCE/'callback-contract.json').read_text())['official_binding']['dictionary_fields']
        info=dict(zip(fields,(123,456,None,7)))
        self.assertNotIn('publisher_gid',info)
        payload={'connected':True,'armed':False}; received=[]
        class FakeHandle:
            def __enter__(self):return self
            def __exit__(self,*args):return False
            def take_message(self,msg_type,raw):return payload,info
        async def invoke(callback,*args):return callback(*args)
        only=object()
        namespace={'Subscription':SimpleNamespace(CallbackType=SimpleNamespace(MessageOnly=only)),
                   'InvalidHandle':type('FakeInvalidHandle',(Exception,),{}), 'await_or_execute':invoke}
        exec(compile((EVIDENCE/'installed_executor_take_subscription.py').read_text(),
                     'installed-executor-offline-extract','exec'),namespace)
        sub=SimpleNamespace(handle=FakeHandle(),msg_type=object(),raw=False,_callback_type=object(),
                            callback=lambda msg,metadata:received.append((msg,metadata,callback_metadata(metadata))))
        action=namespace['_take_subscription'](None,sub)
        asyncio.run(action())
        self.assertIs(received[0][0],payload)
        self.assertIs(received[0][1],info)
        metadata=received[0][2]
        self.assertIsNone(metadata['publisher_gid_hex'])
        self.assertEqual(metadata['publisher_gid_reason'],'missing_or_null')
        self.assertEqual(metadata['middleware_source_ns'],123)
        self.assertEqual(metadata['middleware_received_ns'],456)

if __name__=='__main__':unittest.main()
