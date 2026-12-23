"""Integration contracts in memory; no simulator, network or file deletion."""
import copy
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import MagicMock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    from risk_narrow_bridge_eval_omnet import EventRun
except ImportError:
    EventRun = None


def case():
    return dict(case_id='testcase', target_events=20, events=[dict(event_id=1, start_time=20.,
        deployment_deadline=25., window_s=22., ego_id='ego', risk_id='risk', direction='westbound',
        approach_edge='0#3', bridge_entry_edge='0#2', exit_edge='22#0',
        ego_lane=0, risk_lane=1, ego_depart_pos=37., risk_depart_pos=50.5,
        ego_speed=9., risk_speed=5., risk_hold_s=3.3, gap_m=9., speed_limit=10.,t_ideal=10.,t_max=20.,
        ego_type_id='HDV_car',risk_type_id='CAV_car')])


def snapshots():
    def sample(vid, index, pos, speed):
        return dict(veh_id=vid,time=20.,road='0#3',lane_index=index,lane_id='0#3_'+str(index),
                    lane_pos=pos,speed=speed,length=4.5,width=1.8,type_id='HDV_car',
                    pos=(pos,index*3.5),velocity=(speed,0.),heading=(1.,0.))
    return {'ego':sample('ego',0,37.,9.),'risk':sample('risk',1,50.5,5.)}


class EvaluationTests(unittest.TestCase):
    def run_instance(self, baseline_ids=None):
        self.assertIsNotNone(EventRun, 'event runtime has not been implemented')
        api = MagicMock()
        api.vehicle.getSpeed.return_value=9.
        api.vehicle.getLeader.return_value=('risk',9.)
        api.vehicle.getColor.return_value=(255,255,0,255)
        api.vehicle.getSpeedMode.return_value=31
        api.vehicle.getLaneChangeMode.return_value=1621
        api.vehicle.getDecel.return_value=4.5
        api.vehicle.getEmergencyDecel.return_value=9.
        run=EventRun(case(),api,mode='baseline',baseline_ids=baseline_ids)
        return run,api

    def advance(self, run, now, data=None, **kwargs):
        data=copy.deepcopy(snapshots() if data is None else data)
        for d in data.values():
            d['time']=now
        return run.step(now,data,**kwargs)

    def test_deployed_alone_does_not_count_as_effective_risk(self):
        run,api=self.run_instance()
        self.advance(run,20.)
        api.vehicle.getLeader.return_value=None
        self.advance(run,20.1)
        self.advance(run,42.1)
        row=run.ledger.rows[0]
        self.assertTrue(row['injection_command_accepted'])
        self.assertFalse(row['valid'])
        self.assertEqual(run.ledger.summary()['N'],0)

    def test_physical_risk_without_red_is_valid_and_stopped_avoidance_succeeds(self):
        run,api=self.run_instance()
        self.advance(run,20.)
        data=snapshots();data['risk'].update(lane_index=0,lane_id='0#3_0')
        self.advance(run,20.01,data)
        data['ego'].update(speed=0.,velocity=(0.,0.))
        self.advance(run,20.02,data)
        self.advance(run,42.1,data)
        row=run.ledger.rows[0]
        self.assertTrue(row['valid'])
        self.assertTrue(row['success'])
        self.assertFalse(row['warned'])
        self.assertEqual(row['performance_score'],0.)

    def test_collateral_collision_of_risk_car_is_failure(self):
        run,api=self.run_instance(baseline_ids={1})
        self.advance(run,20.)
        collision=types.SimpleNamespace(collider='risk',victim='background',colliderSpeed=5.,victimSpeed=0.)
        data=snapshots();data['background']=dict(data['ego'],veh_id='background',lane_pos=54.,pos=(54.,0.),speed=0.,velocity=(0.,0.))
        self.advance(run,20.01,data,collisions=[collision])
        self.advance(run,20.02,data)
        self.advance(run,42.1,data)
        row=run.ledger.rows[0]
        self.assertTrue(row['collision'])
        self.assertFalse(row['pair_collision'])
        self.assertFalse(row['success'])

    def test_teleport_stays_in_denominator_and_cannot_succeed(self):
        run,api=self.run_instance(baseline_ids={1})
        self.advance(run,20.)
        self.advance(run,20.01,teleported={'ego'})
        self.advance(run,20.02)
        self.advance(run,42.1)
        self.assertEqual(run.ledger.summary()['N'],1)
        self.assertFalse(run.ledger.rows[0]['success'])
        self.assertTrue(run.ledger.rows[0]['teleported'])

    def test_baseline_pairing_preserves_early_prevention_in_denominator(self):
        run,api=self.run_instance(baseline_ids={1})
        api.vehicle.getLeader.return_value=None
        self.advance(run,20.)
        data=snapshots();data['risk'].update(lane_index=0,lane_id='0#3_0')
        for time in (20.01,20.02,42.1):self.advance(run,time,data)
        self.assertTrue(run.ledger.rows[0]['valid'])
        self.assertEqual(run.ledger.rows[0]['evidence_source'],'paired_baseline')

    def test_baseline_cannot_validate_an_unexecuted_merge(self):
        run,api=self.run_instance(baseline_ids={1})
        api.vehicle.getLeader.return_value=None
        for time in (20.,20.01,20.02,42.1):self.advance(run,time)
        row=run.ledger.rows[0]
        self.assertFalse(row['merge_confirmed'])
        self.assertFalse(row['valid'])
        self.assertFalse(row['success'])

    def test_physical_ttc_does_not_depend_on_traci_min_gap_offset(self):
        run,api=self.run_instance()
        self.advance(run,20.)
        data=snapshots()
        data['risk'].update(lane_index=0,lane_id='0#3_0',lane_pos=53.5,pos=(53.5,0.))
        # Physical gap=53.5-4.5-37=12m; getLeader returns 9m after
        # subtracting the HDV minGap=3. Physical TTC is 3s, not 2.25s.
        for time in (20.01,20.02,42.1):self.advance(run,time,data)
        row=run.ledger.rows[0]
        self.assertAlmostEqual(row['min_ttc'],3.)
        self.assertFalse(row['valid'])

    def test_connection_failure_never_turns_partial_window_into_success(self):
        run,api=self.run_instance(baseline_ids={1})
        self.advance(run,20.)
        run.finalize_incomplete(20.1,snapshots(),reason='simulation_error')
        row=run.ledger.rows[0]
        self.assertFalse(row['complete_window'])
        self.assertFalse(row['success'])


if __name__=='__main__':unittest.main(verbosity=2)
