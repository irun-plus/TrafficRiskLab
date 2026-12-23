"""Run the complete client entry using a finite in-memory TraCI transcript.

This tests orchestration and output, not SUMO dynamics or collision avoidance.
New test files are retained; no file is deleted.
"""
import json
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import MagicMock, patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import risk_narrow_bridge_eval_omnet as entry
from scene13_experiment import load_manifest


class EntryPointTests(unittest.TestCase):
    def exercise(self, fail=False):
        directory=Path(__file__).resolve().parents[1]/'experiments/p20_seed7_events20'
        case=load_manifest(directory)
        # Sparse observations intentionally exercise event boundaries; they are
        # not simulator steps and make no statement about physical outcomes.
        times=[0.]
        for event in case['events']:
            times.extend(event['start_time']+offset for offset in (0.,.5,1.,1.01,21.99,22.))
        times.append(599.99)
        clock={'index':0}
        def now():return times[clock['index']]
        def current():
            for event in case['events']:
                if event['start_time']<=now()<=event['start_time']+22.:return event
            return None
        def ids():
            event=current()
            return [event['ego_id'],event['risk_id']] if event else []
        def data(vid):
            event=current();role='ego' if vid==event['ego_id'] else 'risk';elapsed=now()-event['start_time']
            pos=event[role+'_depart_pos']+event[role+'_speed']*min(2.,elapsed)
            return dict(road=event['approach_edge'],lane=event[role+'_lane'] if elapsed==0 else 0,
                        pos=pos,speed=event[role+'_speed'] if elapsed<2. else 0.)
        api=types.ModuleType('traci');api.vehicle=MagicMock();api.simulation=MagicMock();api.trafficlight=MagicMock()
        api.trafficlight.getIDList.return_value=[]
        api.simulation.getTime.side_effect=now
        api.simulation.getDeltaT.return_value=.01
        api.simulation.getMinExpectedNumber.return_value=1
        for method in ('getCollisions','getArrivedIDList','getStartingTeleportIDList'):
            getattr(api.simulation,method).return_value=[]
        v=api.vehicle
        v.getIDList.side_effect=ids
        v.getAngle.return_value=90.
        v.getSpeed.side_effect=lambda vid:data(vid)['speed']
        v.getPosition.side_effect=lambda vid:(data(vid)['pos'],0.)
        v.getLanePosition.side_effect=lambda vid:data(vid)['pos']
        v.getRoadID.side_effect=lambda vid:data(vid)['road']
        v.getLaneIndex.side_effect=lambda vid:data(vid)['lane']
        v.getLaneID.side_effect=lambda vid:data(vid)['road']+'_'+str(data(vid)['lane'])
        v.getLength.return_value=4.5;v.getWidth.return_value=1.8
        v.getTypeID.side_effect=lambda vid:case['vehicle_type_assignments'][vid]
        v.getSpeedMode.return_value=31;v.getLaneChangeMode.return_value=1621
        v.getDecel.return_value=4.5;v.getEmergencyDecel.return_value=9.;v.getMaxSpeedLat.return_value=1.
        v.getLeader.side_effect=lambda vid,distance:(current()['risk_id'],5.)
        v.getColor.return_value=(255,255,0,255)
        client=MagicMock(connected=True)
        def tick():
            if fail:return False
            clock['index']+=1
            return True
        client.tick.side_effect=tick
        risk=types.ModuleType('risk_try');risk.SumoClient=MagicMock(return_value=client)
        output=Path(tempfile.mkdtemp(prefix='scene13-memory-transcript-'))
        args=types.SimpleNamespace(case=directory,directory=directory,baseline_report=None,mode='baseline',
            output_dir=output,host='localhost',port=52368,brake_decel=6.)
        with patch.dict(sys.modules,{'traci':api,'risk_try':risk}),self.assertLogs(level='INFO'):
            code=entry.run(args)
        client.close.assert_called_once()
        risk.SumoClient.assert_called_once_with(host='localhost',port=52368,client_order=1,num_retries=30)
        report_path=next(output.rglob('summary.json'))
        return code,json.loads(report_path.read_text(encoding='utf-8')),report_path

    def test_twenty_event_transcript_is_written_with_complete_counts(self):
        code,report,path=self.exercise()
        self.assertEqual(code,0)
        self.assertEqual(report['N'],20)
        self.assertEqual(report['N_scored'],20)
        self.assertEqual(report['N_complete_window'],20)
        self.assertTrue(report['complete'])
        self.assertEqual(report['run_status'],'completed')
        self.assertTrue((path.parent/'events.csv').is_file())
        self.assertEqual(report['traffic_penetration']['observed_unique_vehicles'],40)

    def test_first_step_disconnect_writes_partial_report_and_nonzero_exit(self):
        code,report,path=self.exercise(fail=True)
        self.assertEqual(code,1)
        self.assertEqual(report['run_status'],'failed')
        self.assertFalse(report['complete'])
        self.assertFalse(report['baseline_accepted'])
        self.assertEqual(report['N'],0)


if __name__=='__main__':unittest.main(verbosity=2)
