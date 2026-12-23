"""Memory-only regression for risk ownership and warning-triggered braking."""
import importlib.util
from pathlib import Path
import sys
import unittest
from unittest.mock import MagicMock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    from scene13_risk_control import RiskController
except ImportError:
    RiskController = None


def event():
    return dict(event_id=1, start_time=20., deployment_deadline=25., window_s=22.,
                ego_id='ego', risk_id='risk', approach_edge='0#3', ego_lane=0, risk_lane=1,
                ego_speed=9., risk_speed=5., risk_hold_s=3.3, gap_m=9.,
                ego_depart_pos=37., risk_depart_pos=50.5)


class RiskControlTests(unittest.TestCase):
    def controller(self, mode='joint'):
        self.assertIsNotNone(RiskController, 'risk controller has not been implemented')
        api = MagicMock()
        api.vehicle.getSpeed.return_value = 9.
        api.vehicle.getColor.return_value = (255, 255, 0, 255)
        api.vehicle.getLeader.return_value = ('risk', 9.)
        api.vehicle.getDecel.return_value = 4.5
        api.vehicle.getEmergencyDecel.return_value = 9.
        api.vehicle.getSpeedMode.return_value = 31
        api.vehicle.getLaneChangeMode.return_value = 1621
        api.vehicle.getMinGap.return_value = 3.
        api.vehicle.getMaxSpeedLat.return_value = 1.
        api.simulation.getDeltaT.return_value = .01
        controller = RiskController([event()], api, mode=mode)
        return controller, api

    def snapshots(self):
        return {'ego':dict(road='0#3', lane_index=0, lane_pos=37., speed=9., length=4.5),
                'risk':dict(road='0#3', lane_index=1, lane_pos=50.5, speed=5., length=4.5)}

    def test_deploy_waits_for_both_planned_vehicles(self):
        c, api = self.controller()
        c.step(20., {'ego':self.snapshots()['ego']})
        api.vehicle.changeLane.assert_not_called()
        self.assertFalse(c.states[1]['deployed'])

    def test_gap_and_initial_geometry_are_checked_before_injection(self):
        c, api = self.controller()
        snapshots = self.snapshots()
        snapshots['ego']['lane_pos'] = 49.
        c.step(20., snapshots)
        api.vehicle.changeLane.assert_not_called()

    def test_deploy_once_does_not_repeat_fault_speed_over_warning(self):
        c, api = self.controller()
        c.step(20., self.snapshots())
        api.vehicle.changeLane.assert_called_once_with('risk', 0, 3.3)
        api.vehicle.setMaxSpeedLat.assert_called_once_with('risk',3.5)
        self.assertTrue(c.states[1]['deployed'])
        api.vehicle.getColor.return_value = (255, 0, 0, 255)
        c.step(20.2, self.snapshots())
        api.vehicle.slowDown.assert_called_once()
        self.assertIn('ego', c.intervened)
        self.assertEqual(c.states[1]['warning_time'], 20.2)
        api.vehicle.setSpeed.reset_mock()
        c.step(20.4, self.snapshots())
        api.vehicle.slowDown.assert_called_once()
        self.assertNotIn(('ego', 9.), [tuple(call.args) for call in api.vehicle.setSpeed.call_args_list])

    def test_baseline_ignores_red_and_restores_original_model_after_pulse(self):
        c, api = self.controller(mode='baseline')
        c.step(20., self.snapshots())
        api.vehicle.getColor.return_value = (255, 0, 0, 255)
        c.step(20.2, self.snapshots())
        api.vehicle.slowDown.assert_not_called()
        c.step(23.4, self.snapshots())
        self.assertIn(('ego', -1), [tuple(call.args) for call in api.vehicle.setSpeed.call_args_list])
        self.assertIn(('risk', -1), [tuple(call.args) for call in api.vehicle.setSpeed.call_args_list])
        self.assertIn(('risk',1.), [tuple(call.args) for call in api.vehicle.setMaxSpeedLat.call_args_list])

    def test_no_resume_until_stopped_and_safe_gap(self):
        c, api = self.controller()
        c.step(20., self.snapshots())
        api.vehicle.getColor.return_value = (255, 0, 0, 255)
        c.step(20.1, self.snapshots())
        api.vehicle.getSpeed.return_value = 0.105
        api.vehicle.getLeader.return_value = ('risk', 1.)
        api.vehicle.setSpeed.reset_mock()
        c.step(22., self.snapshots())
        self.assertIn(('ego', 0.), [tuple(call.args) for call in api.vehicle.setSpeed.call_args_list])
        self.assertEqual(c.states[1]['ego_control'], 'holding')
        api.vehicle.getLeader.return_value = ('risk', 12.)
        c.step(22.1, self.snapshots())
        self.assertEqual(c.states[1]['ego_control'], 'resumed')
        self.assertIn('ego', c.intervened)


if __name__ == '__main__':
    unittest.main(verbosity=2)
