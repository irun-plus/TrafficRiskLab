"""Random-slowdown controller regression; all API calls use memory doubles."""
from pathlib import Path
import sys
import unittest
from unittest.mock import MagicMock
from unittest.mock import patch
import copy
import json
import tempfile
import types

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
try:
    from probe_bridge_slowdown_omnet import SlowdownProbe
except ImportError:
    SlowdownProbe=None


def samples():
    return {'front':dict(road='9',lane_id='9_0',lane_pos=34.,length=4.5,speed=9.,lane_length=53.),
            'rear':dict(road='9',lane_id='9_0',lane_pos=19.5,length=4.5,speed=9.,lane_length=53.)}


class RandomSlowdownTests(unittest.TestCase):
    def make(self,mode='joint',seed=7):
        self.assertIsNotNone(SlowdownProbe,'slowdown probe not implemented')
        api=MagicMock()
        api.vehicle.getLeader.side_effect=lambda vid,dist:('front',7.) if vid=='rear' else None
        api.vehicle.getColor.return_value=(255,255,0,255)
        api.vehicle.getSpeed.return_value=9.
        api.vehicle.getSpeedMode.return_value=31
        api.vehicle.getDecel.return_value=4.5
        api.vehicle.getEmergencyDecel.return_value=9.
        api.simulation.getDeltaT.return_value=.01
        return SlowdownProbe(api,{'9','-9'},mode=mode,seed=seed,begin=0.,target=20),api

    def test_only_real_same_lane_bridge_pairs_can_be_selected(self):
        probe,api=self.make()
        data=samples();data['front']['road']='wide'
        probe.step(0.,data)
        api.vehicle.slowDown.assert_not_called()
        self.assertIsNone(probe.active)

    def test_reproducible_brake_parameters_and_no_false_red(self):
        p,a=self.make(seed=7);q,b=self.make(seed=7)
        p.step(0.,samples());q.step(0.,samples())
        self.assertEqual(p.active['target_speed'],q.active['target_speed'])
        self.assertEqual(p.active['hold_s'],q.active['hold_s'])
        self.assertEqual(p.active['initial_gap_m'],10.)
        self.assertGreater(p.active['target_speed'],0.)
        a.vehicle.slowDown.assert_called_once()
        a.vehicle.setColor.assert_not_called()
        self.assertEqual(a.vehicle.slowDown.call_args.args[0],'front')

    def test_real_warning_replaces_rear_fault_speed_once(self):
        probe,api=self.make();probe.step(0.,samples())
        api.vehicle.getColor.return_value=(255,0,0,255)
        probe.step(.5,samples())
        self.assertTrue(probe.active['warned'])
        self.assertEqual(api.vehicle.slowDown.call_count,2)
        api.vehicle.setSpeed.reset_mock()
        probe.step(.6,samples())
        self.assertEqual(api.vehicle.slowDown.call_count,2)
        self.assertNotIn(('rear',9.),[tuple(c.args) for c in api.vehicle.setSpeed.call_args_list])

    def test_baseline_ignores_red_and_has_finite_reaction_delay(self):
        probe,api=self.make(mode='baseline');probe.step(0.,samples())
        api.vehicle.getColor.return_value=(255,0,0,255)
        probe.step(.5,samples())
        self.assertFalse(probe.active['warned'])
        probe.step(2.1,samples())
        self.assertIn(('rear',-1),[tuple(c.args) for c in api.vehicle.setSpeed.call_args_list])
        self.assertEqual(api.vehicle.slowDown.call_count,1)

    def test_pair_collision_and_missing_followers_cannot_be_success(self):
        probe,api=self.make();probe.step(0.,samples())
        probe.step(1.,samples(),collisions=[{'collider':'rear','victim':'front'}])
        probe.step(10.1,samples())
        self.assertTrue(probe.events[0]['collision'])
        self.assertFalse(probe.events[0]['avoided'])
        self.assertEqual(probe.summary()['injections'],1)

    def test_ttc_uses_physical_gap_and_resume_does_not_reset_hold_forever(self):
        probe,api=self.make();probe.step(0.,samples())
        data=samples();data['front']['speed']=5.
        probe.step(1.,data)
        self.assertAlmostEqual(probe.active['min_ttc'],2.5)
        probe.finish(1.1,data,'interrupted',False)
        self.assertFalse(probe.events[0]['complete_window'])

    def test_front_holds_target_after_ramp_then_restores_model(self):
        probe,api=self.make();probe.step(0.,samples())
        ramp=probe.active['slowdown_s'];target=probe.active['target_speed']
        api.vehicle.setSpeed.reset_mock()
        probe.step(ramp+.01,samples())
        self.assertIn(('front',target),[tuple(c.args) for c in api.vehicle.setSpeed.call_args_list])
        probe.step(probe.active['front_release']+.01,samples())
        self.assertIn(('front',-1),[tuple(c.args) for c in api.vehicle.setSpeed.call_args_list])

    def test_prior_step_collision_or_teleport_disqualifies_pair(self):
        probe,api=self.make()
        probe.step(0.,samples(),collisions=[{'collider':'rear','victim':'front'}])
        self.assertIsNone(probe.active)
        probe.step(.1,samples(),teleported=['front'])
        self.assertIsNone(probe.active)

    def test_initial_risk_is_disclosed(self):
        probe,api=self.make();data=samples();data['front']['speed']=4.
        probe.step(0.,data)
        self.assertEqual(probe.active['initial_ttc_s'],2.)
        self.assertTrue(probe.active['initial_physical_risk'])

    def test_failed_restore_is_recorded_and_other_vehicle_restored(self):
        probe,api=self.make();probe.step(0.,samples())
        def setmode(vid,mode):
            if vid=='front':raise RuntimeError('vehicle gone')
        api.vehicle.setSpeedMode.side_effect=setmode
        with self.assertLogs(level='ERROR'):
            probe.finish(.5,samples(),'interrupted',False)
        self.assertEqual(len(probe.events),1)
        self.assertIn(('rear',-1),[tuple(c.args) for c in api.vehicle.setSpeed.call_args_list])
        self.assertEqual(probe.events[0]['restore_errors'][0]['vehicle_id'],'front')

    def test_full_entry_writes_trace_and_partial_count_without_a_real_connection(self):
        report,client,api,code=self.run_memory_entry()
        self.assertEqual(code,2) # This transcript has one injection, not 20.
        data=json.loads(report.read_text(encoding='utf-8'))
        self.assertEqual(data['run_status'],'completed')
        self.assertEqual(data['injections'],1)
        self.assertTrue((report.parent/'trace.csv').is_file())
        client.close.assert_called_once()

    def test_entry_interrupt_restores_vehicle_models_and_writes_actions(self):
        report,client,api,code=self.run_memory_entry(interrupt=True)
        self.assertEqual(code,130)
        self.assertIn(('s13_ego_01',-1),[tuple(c.args) for c in api.vehicle.setSpeed.call_args_list])
        self.assertIn('control_restored',(report.parent/'actions.csv').read_text(encoding='utf-8-sig'))

    def test_entry_stops_when_requested_observations_finished(self):
        report,client,api,code=self.run_memory_entry(target=1)
        self.assertEqual(code,0)
        data=json.loads(report.read_text(encoding='utf-8'))
        self.assertEqual(data['simulation_time'],31.)

    def test_entry_broken_connection_keeps_partial_report_without_restore_commands(self):
        report,client,api,code=self.run_memory_entry(broken=True)
        self.assertEqual(code,1)
        self.assertNotIn(('s13_ego_01',-1),[tuple(c.args) for c in api.vehicle.setSpeed.call_args_list])
        data=json.loads(report.read_text(encoding='utf-8'))
        self.assertFalse(data['target_reached'])
        self.assertEqual(data['complete_windows'],0)
        self.assertIn('control_restore_skipped',(report.parent/'actions.csv').read_text(encoding='utf-8-sig'))

    def test_entry_snapshots_revised_ini_with_new_identity_without_changing_live_manifest(self):
        import probe_bridge_slowdown_omnet as module
        report,client,api,code=self.run_memory_entry(ini_changed=True)
        self.assertEqual(code,2)
        data=json.loads(report.read_text(encoding='utf-8'))
        self.assertEqual(data['input_validation']['status'],'diagnostic_ini_revision')
        snapshot=report.parent/'case_inputs'
        checked=module.load_manifest(snapshot)
        original=json.loads((snapshot/'recorded_scene13_events.json').read_text(encoding='utf-8-sig'))
        self.assertEqual(data['case_id'],checked['case_id'])
        self.assertNotEqual(data['case_id'],original['case_id'])
        self.assertIn('# memory layout',(snapshot/'scene13.ini').read_text(encoding='utf-8'))

    def run_memory_entry(self,interrupt=False,target=20,broken=False,ini_changed=False):
        import probe_bridge_slowdown_omnet as module
        directory=Path(__file__).resolve().parents[1]/'experiments/p20_seed7_events20'
        case=module.load_manifest(directory)
        if ini_changed:
            from scene13_experiment import LIVE_FILES,ASSETS,MANIFEST_NAME
            copied=Path(tempfile.mkdtemp(prefix='scene13-revised-ini-memory-'))
            for name in LIVE_FILES+ASSETS+(MANIFEST_NAME,):
                (copied/name).write_bytes((directory/name).read_bytes())
            with (copied/'scene13.ini').open('ab') as stream:stream.write(b'\n# memory layout\n')
            directory=copied
        front,rear='s13_risk_01','s13_ego_01'
        transcript=samples()
        transcript={front:dict(transcript['front'],veh_id=front,type_id=case['vehicle_type_assignments'][front]),
                    rear:dict(transcript['rear'],veh_id=rear,type_id=case['vehicle_type_assignments'][rear])}
        api=types.ModuleType('traci');api.vehicle=MagicMock();api.simulation=MagicMock();api.lane=MagicMock()
        api.vehicle.getLeader.side_effect=lambda vid,dist:(front,7.) if vid==rear else None
        api.vehicle.getColor.return_value=(255,255,0,255)
        api.vehicle.getSpeedMode.return_value=31;api.vehicle.getDecel.return_value=4.5
        api.vehicle.getEmergencyDecel.return_value=9.;api.lane.getLength.return_value=53.
        clock={'i':0};times=[20.,20.1,31.,599.99]
        api.simulation.getTime.side_effect=lambda:times[clock['i']]
        api.simulation.getDeltaT.return_value=.01
        api.simulation.getMinExpectedNumber.return_value=1
        for method in ('getCollisions','getArrivedIDList','getStartingTeleportIDList'):
            getattr(api.simulation,method).return_value=[]
        def snapshots(_):
            data=copy.deepcopy(transcript)
            for row in data.values():row['time']=times[clock['i']]
            return data
        client=MagicMock(connected=True)
        def tick():
            if interrupt:raise KeyboardInterrupt()
            if broken:return False
            clock['i']+=1;return True
        client.tick.side_effect=tick
        risk=types.ModuleType('risk_try');risk.SumoClient=MagicMock(return_value=client)
        output=Path(tempfile.mkdtemp(prefix='scene13-slowdown-memory-'))
        with patch.dict(sys.modules,{'traci':api,'risk_try':risk}),patch.object(module,'read_snapshots',side_effect=snapshots),self.assertLogs(level='INFO'):
            code=module.main(['--port','52368','--mode','baseline','--events',str(target),'--directory',str(directory),'--output-dir',str(output)])
        report=next(output.rglob('summary.json'))
        return report,client,api,code


if __name__=='__main__':unittest.main(verbosity=2)
