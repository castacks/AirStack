"""Regression tests for the separation of the benchmark from injury estimates."""
import json
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from unittest.mock import patch

import world
from survivors import custom, workload


def scene(event='fire'):
    buildings=[dict(id=str(i),kind='office',grade=i%3,occupants=16,width=24,depth=20,
                    hazard={},rule={'levels':3}) for i in range(30)]
    return dict(schema='disasterworld.scene/1',locality='urban',disaster=event,
                width=1000,depth=1000,level=3,layout=3,seed=23,buildings=buildings,sources=[])


class SearchWorkload(unittest.TestCase):
    def test_exposure(self):
        for event in workload.EVENTS:
            d=scene(event)
            pop=workload.exposure(d)
            weights={s['site']:s['search_weight'] for s in pop['sites']}
            self.assertEqual([weights[str(i)] for i in range(3)],[0,2,6])
            self.assertFalse(any('base_rate' in r for r in pop['sites']))
            self.assertEqual(custom.plan(d,'auto',seed=8)['affected_occupants'],320)
            d['buildings'].reverse()
            self.assertEqual(pop,workload.exposure(d))
            for b in d['buildings']:
                b['occupants']=0
            self.assertEqual(custom.plan(d,'auto',seed=3)['requested'],0)

    def test_response(self):
        for event in ('hurricane','tornado','fire'):
            d=scene(event)
            target=custom.plan(d,'auto',seed=7)['requested']
            self.assertEqual(target,11)
            self.assertEqual(custom.plan(d,'auto',seed=9,scale=2)['requested'],21)
            self.assertEqual(custom.plan(d,30,seed=9)['requested'],30)
            self.assertEqual(workload.target(d,workload.exposure(d)),target)
            with self.assertRaises(ValueError):
                workload.exposure(dict(d,buildings=d['buildings']*2))

    def test_planning_without_legacy_model(self):
        with patch.dict(sys.modules,{'injury_model':None}), tempfile.TemporaryDirectory() as tmp:
            src=Path(tmp)/'legacy.json'
            for event in workload.EVENTS:
                d=scene(event)
                for limit in (0,None):
                    d['population']=dict(model='disasterworld.injured/2',period='day',limit=limit,
                                         seed=23,acute=.1,scale=.001,sites=[],cases=[])
                    src.write_text(json.dumps(d))
                    args=['world.py','--from-plan',str(src),'--out',tmp,'--plan-only']
                    with patch('sys.argv',args),redirect_stdout(StringIO()):
                        world.main()
                    pattern='*max0.json' if limit==0 else '*search-auto.json'
                    output,=Path(tmp).glob(pattern)
                    cfg=json.loads(output.read_text())['population']
                    self.assertEqual(cfg['scale'],1.)
                    self.assertEqual(cfg['workload_model'],workload.MODEL)
                    self.assertEqual(cfg['requested'],0 if limit==0 else cfg['auto_target'])
                    self.assertGreater(cfg['auto_target'],1)
                    output.unlink()
