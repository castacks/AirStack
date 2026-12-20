"""One-off search targets and bounded placement without Blender or a bank."""
from collections import Counter
from contextlib import redirect_stdout
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import world
from survivors import custom


def scene(**options):
    b = dict(id='a', kind='office', grade=1, width=40, depth=40, hazard={}, rule={'levels':5})
    return dict(dict(locality='suburban', disaster='earthquake', level=3, seed=23, width=500,
                     depth=500, buildings=[b]), **options)


class CustomSurvivors(unittest.TestCase):
    def test_fixed_banks_only(self):
        from quake_people import require_benchmark_world
        d = dict(scene(width=1000,depth=1000), layout=3, terrain=dict(profile='rolling',seed=23),
                 appearance='auto', collapse_rate=.17)
        require_benchmark_world(d)
        for override in (dict(seed=42),dict(width=1001),dict(layout=1),
                         dict(population=custom.plan(d,0,seed=23))):
            with self.assertRaises(ValueError):
                require_benchmark_world(dict(d,**override))

    def test_workload(self):
        for size, auto in [(500,50),(1000,200)]:
            d = scene(width=size,depth=size)
            forecast = custom.plan(d,'auto',seed=0)
            self.assertEqual(forecast['requested'],auto)
            self.assertEqual(custom.plan(d,'auto',seed=9),dict(forecast,seed=9))
            for count in [0,7,40000]:
                explicit = custom.plan(d,count,seed=5)
                self.assertEqual(explicit['requested'],count)
                self.assertEqual(explicit['auto_target'],auto)
            for invalid in (False, None, -1, 1.5, '55'):
                with self.assertRaises(ValueError):
                    custom.plan(d,invalid,seed=5)

    def test_no_unaffected_filler(self):
        for event in ('earthquake','hurricane','tornado','fire'):
            for d in (scene(disaster=event,level=0),scene(disaster=event,buildings=[])):
                self.assertEqual(custom.plan(d,'auto',seed=0)['requested'],0)
                self.assertEqual(custom.plan(d,5,seed=0)['requested'],5)
            d = scene(disaster=event)
            self.assertEqual(custom.plan(d,'auto',seed=0,scale=0.)['requested'],0)
        d = scene()
        d['buildings'][0]['kind'] = 'ranch'
        pop = custom.plan(d,'auto',seed=0)
        self.assertLess(pop['affected_occupants'], 50)
        self.assertEqual(pop['requested'],pop['affected_occupants'])

    def test_sequential_sampling(self):
        def schedule(seed,goal):
            sites = {i:dict(occupants=3,state='slight',mass=1.) for i in range(9)}
            sites[0]['occupants'] = 0
            sites[1]['state'] = 'intact'
            sites[2]['mass'] = 0
            attempts = []
            def attempt(i,trial):
                attempts.append((i,trial))
                return i != 3
            placed = custom.select(sites,goal,seed,attempt)
            return placed,attempts
        result, attempts = schedule(91,200)
        self.assertEqual(result,Counter({k:3 for k in range(4,9)}))
        self.assertEqual(len(attempts),19)
        self.assertEqual(schedule(91,0),({},[]))
        self.assertEqual(schedule(91,200),(result,attempts))
        self.assertNotEqual(schedule(17,200)[1],attempts)
        self.assertEqual(sum(schedule(91,7)[0].values()),7)

    def test_custom_plan_and_replay(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)
            config = path/'example.json'
            config.write_text(json.dumps(dict(no_glass=True, survivor_seed=9)))
            def run(*args):
                with patch('sys.argv',['world.py','--out',tmp,'--plan-only',*map(str,args)]), \
                        patch('world.create',return_value=dict(scene(),schema='disasterworld.scene/1',sources=[],layout=3)), \
                        redirect_stdout(StringIO()):
                    world.main()
            run('--config',config)
            plan, = path.glob('*search-auto*.json')
            data = json.loads(plan.read_text())
            pop = data['population']
            self.assertEqual(pop['requested'],50)
            self.assertFalse(pop['glass'])
            self.assertFalse(set(pop) & {'bank','cases','rows','locations'})
            run('--from-plan',plan,'--survivor-seed','0','--survivor-count','62')
            replay, = path.glob('*search-62*.json')
            second = json.loads(replay.read_text())
            self.assertEqual(second.pop('population'),dict(pop,seed=0,limit=62,survivor_count=62,requested=62))
            data.pop('population')
            self.assertEqual(second,data)
            self.assertFalse(list(path.glob('*.bank.json')))
