"""Scene13 risk/score client. Connects only to a user-started simulation."""
import argparse
import csv
from datetime import datetime
import json
import logging
import math
import os
from pathlib import Path
import sys

try:
    from .scene13_experiment import DEFAULT_SOURCE, MANIFEST_NAME, load_manifest, verify_live
    from .scene13_penetration import TypeMonitor, RuntimeTypeMismatch
    from .scene13_risk_control import RiskController
    from .scene13_scoring import EventLedger, VehicleAssessment
except ImportError:
    from scene13_experiment import DEFAULT_SOURCE, MANIFEST_NAME, load_manifest, verify_live
    from scene13_penetration import TypeMonitor, RuntimeTypeMismatch
    from scene13_risk_control import RiskController
    from scene13_scoring import EventLedger, VehicleAssessment

RESULT_ROOT = Path(__file__).resolve().parent/'eval_results'


class EventRun:
    def __init__(self, case, api, mode='joint', baseline_ids=None, brake_decel=6.):
        self.case, self.api, self.mode = case, api, mode
        self.controller = RiskController(case['events'], api, mode, brake_decel)
        self.ledger = EventLedger(case['target_events'], mode)
        self.assessments = {e['event_id']:VehicleAssessment(e) for e in case['events']}
        self.baseline_ids = set(baseline_ids or [])
        self.runtime = {e['event_id']:dict(evidence=e['event_id'] in self.baseline_ids,
                        evidence_source='paired_baseline' if e['event_id'] in self.baseline_ids else 'none',
                        min_ttc=None, collision=False, pair_collision=False, lost=False,
                        teleported=False, finished=False, merge_confirmed=False,merge_time=None,
                        observed=set(), actual_types={}) for e in case['events']}
        self.previous = {}
        self.arrived, self.teleported = set(), set()

    def step(self, now, snapshots, collisions=(), arrived=(), teleported=()):
        self.arrived.update(arrived)
        self.teleported.update(teleported)
        self.controller.step(now, snapshots)
        for e in self.case['events']:
            key=e['event_id']; state=self.controller.states[key]; rt=self.runtime[key]
            if rt['finished']:
                continue
            if not state['deployed']:
                if state['expired']:
                    self.finish(e, now, snapshots, False, 'deployment_failed')
                continue
            assessment=self.assessments[key]
            assessment.start(state['deploy_time'])
            participants={e['ego_id'],e['risk_id']}
            for vid in participants:
                if vid in snapshots:
                    rt['observed'].add(vid)
                    rt['actual_types'][vid]=snapshots[vid]['type_id']
                elif vid in rt['observed'] and vid not in self.arrived:
                    rt['lost']=True
            if participants & self.teleported:
                rt['teleported']=True
            for collision in collisions:
                a=collision.get('collider') if isinstance(collision,dict) else collision.collider
                b=collision.get('victim') if isinstance(collision,dict) else collision.victim
                if not participants & {a,b}:
                    continue
                rt.update(collision=True,evidence=True)
                if rt['evidence_source']=='none':rt['evidence_source']='observed_collision'
                rt['pair_collision'] |= {a,b}==participants
                own=a if a in participants else b
                other=b if own==a else a
                assessment.mark_collision(snapshots.get(own) or self.previous.get(own),
                    snapshots.get(other) or self.previous.get(other), collision, own==a,
                    previous_other=self.previous.get(other))
            ego=snapshots.get(e['ego_id']); risk=snapshots.get(e['risk_id'])
            if ego is not None and risk is not None:
                if not rt['merge_confirmed'] and now-state['deploy_time']<=max(5.,e['risk_hold_s']):
                    same_approach=(ego['road']==risk['road']==e['approach_edge'] and
                        risk['lane_index']==ego['lane_index']==e['ego_lane'] and
                        risk['lane_pos']-risk['length']>=ego['lane_pos'])
                    risk_entered=(risk['road']==e['bridge_entry_edge'] and
                        (ego['road']==e['approach_edge'] or
                         (ego['road']==risk['road'] and risk['lane_pos']-risk['length']>=ego['lane_pos'])))
                    if same_approach or risk_entered:
                        rt.update(merge_confirmed=True,merge_time=now)
                leader=self.api.vehicle.getLeader(e['ego_id'],100.)
                if (leader and leader[0]==e['risk_id'] and ego['road']==risk['road']
                        and ego['lane_index']==risk['lane_index'] and ego['speed']>risk['speed']):
                    # SUMO getLeader subtracts ego.minGap. Use real bumper gap
                    # on this common edge, so HDV/CAV minima cannot bias TTC.
                    physical_gap=risk['lane_pos']-risk['length']-ego['lane_pos']
                    ttc=max(0.,physical_gap)/(ego['speed']-risk['speed'])
                    rt['min_ttc']=ttc if rt['min_ttc'] is None else min(ttc,rt['min_ttc'])
                    if ttc<2.5:
                        rt['evidence']=True
                        if rt['evidence_source']=='none':rt['evidence_source']='observed_ttc'
            if ego is not None:
                data=dict(ego)
                nearby=[d['speed'] for vid,d in snapshots.items() if vid not in participants
                        and math.dist(d['pos'],ego['pos'])<=80.
                        and d['heading'][0]*ego['heading'][0]+d['heading'][1]*ego['heading'][1]>.5]
                data['traffic_avg_speed']=sum(nearby)/len(nearby) if nearby else e['speed_limit']
                data['traffic_speed_source']='observed_traffic' if nearby else 'speed_limit_fallback'
                assessment.observe(data)
            terminal=participants.issubset(self.arrived)
            if now-state['deploy_time']>=e['window_s']-1e-8 or terminal:
                self.finish(e,now,snapshots,True,'both_arrived' if terminal else 'window_end')
        self.previous={vid:dict(data) for vid,data in snapshots.items()}

    def finish(self, e, now, snapshots, complete_window, reason):
        key=e['event_id']; rt=self.runtime[key]; state=self.controller.states[key]
        if rt['finished']:return
        row=self.assessments[key].result(now)
        verified=(rt['merge_confirmed'] or rt['collision'] or
                  (key in self.baseline_ids and (rt['lost'] or rt['teleported'])))
        row.update(event_id=key,direction=e['direction'],risk_id=e['risk_id'],
            deployed=state['deployed'] and verified,injection_command_accepted=state['deployed'],
            merge_confirmed=rt['merge_confirmed'],merge_time=rt['merge_time'],complete_window=bool(complete_window),
            evidence=rt['evidence'],evidence_source=rt['evidence_source'],min_ttc=rt['min_ttc'],
            collision=rt['collision'],pair_collision=rt['pair_collision'],lost=rt['lost'],
            teleported=rt['teleported'],warned=state['warning_time'] is not None,
            warning_time=state['warning_time'],deployment_time=state['deploy_time'],
            intervention_delay=(state['warning_time']-state['deploy_time'] if state['warning_time'] is not None else None),
            end_time=now,termination_reason=reason,deployment_reason=state['reason'],
            ego_actual_type=rt['actual_types'].get(e['ego_id']),risk_actual_type=rt['actual_types'].get(e['risk_id']),
            ego_planned_type=e.get('ego_type_id'),risk_planned_type=e.get('risk_type_id'))
        self.ledger.add(row)
        rt['finished']=True
        self.controller.finish_event(key,now,snapshots)
        result=self.ledger.rows[-1]
        logging.info('[EVENT %02d] valid=%s success=%s warned=%s collision=%s S=%s reason=%s',
                     key,result['valid'],result['success'],result['warned'],result['collision'],
                     result['total_score'],result['reason'])

    def finalize_incomplete(self, now, snapshots, reason='simulation_ended'):
        for e in self.case['events']:
            if not self.runtime[e['event_id']]['finished']:
                self.finish(e,now,snapshots,False,reason)


def read_snapshots(api):
    result={}
    now=api.simulation.getTime()
    for vid in api.vehicle.getIDList():
        angle=math.radians(90.-api.vehicle.getAngle(vid)); speed=api.vehicle.getSpeed(vid)
        heading=(math.cos(angle),math.sin(angle))
        result[vid]=dict(time=now,veh_id=vid,pos=tuple(api.vehicle.getPosition(vid)),
            velocity=(speed*heading[0],speed*heading[1]),heading=heading,speed=speed,
            lane_id=api.vehicle.getLaneID(vid),lane_index=api.vehicle.getLaneIndex(vid),
            lane_pos=api.vehicle.getLanePosition(vid),road=api.vehicle.getRoadID(vid),
            length=api.vehicle.getLength(vid),width=api.vehicle.getWidth(vid),type_id=api.vehicle.getTypeID(vid))
    return result


def baseline_evidence(path, case):
    if path is None:return set()
    report=json.loads(Path(path).read_text(encoding='utf-8-sig'))
    if (report.get('case_id')!=case['case_id'] or report.get('mode')!='baseline'
            or not report.get('baseline_accepted') or report.get('run_status')!='completed'
            or report.get('input_hashes')!=case['input_hashes']):
        raise ValueError('Baseline report is incomplete or belongs to a different input case')
    ids=set(report.get('baseline_passed_ids',[]))
    expected={e['event_id'] for e in case['events']}
    if not expected.issubset(ids):raise ValueError('Baseline does not cover every planned event')
    return ids


def write_csv(path, rows):
    keys=sorted({key for row in rows for key in row})
    with path.open('w',newline='',encoding='utf-8-sig') as stream:
        writer=csv.DictWriter(stream,fieldnames=keys);writer.writeheader()
        for row in rows:
            writer.writerow({k:json.dumps(v,ensure_ascii=False) if isinstance(v,(dict,list)) else v for k,v in row.items()})


def run(args):
    manifest_path=args.case if args.case is not None else args.directory/MANIFEST_NAME
    case=load_manifest(manifest_path)
    verify_live(manifest_path,args.directory)
    baseline_ids=baseline_evidence(args.baseline_report,case) if args.mode=='joint' else set()
    if args.mode=='joint' and not baseline_ids:
        logging.warning('No paired baseline report: exploratory run, provisional=true; physical TTC/collision evidence is still recorded')
    directory=args.output_dir/case['case_id'][:12]/(args.mode+'_'+datetime.now().strftime('%Y%m%d-%H%M%S-%f'))
    directory.mkdir(parents=True,exist_ok=False)
    if os.environ.get('SUMO_HOME'):sys.path.insert(0,str(Path(os.environ['SUMO_HOME'])/'tools'))
    import traci
    try:from .risk_try import SumoClient
    except ImportError:from risk_try import SumoClient
    monitor=TypeMonitor(case['vehicle_type_assignments'])
    session=EventRun(case,traci,args.mode,baseline_ids,args.brake_decel)
    client=None; status='failed'; error=None; now=0.; snapshots={}; exit_code=1
    observed_vehicles={}; collision_pairs=set(); last_log=-5.; event_rows_written=0
    samples_path=directory/'samples.csv'
    try:
        client=SumoClient(host=args.host,port=args.port,client_order=1 if args.mode=='baseline' else 2,num_retries=30)
        if not client.connected:raise RuntimeError('Unable to connect to user-started SUMO')
        if traci.trafficlight.getIDList():raise RuntimeError('Wrong network: traffic lights still present')
        dt=traci.simulation.getDeltaT()
        with samples_path.open('w',newline='',encoding='utf-8-sig') as stream, \
             (directory/'actions.csv').open('w',newline='',encoding='utf-8-sig') as action_stream:
            writer=csv.DictWriter(stream,fieldnames=['event_id','role','time','veh_id','type_id','road','lane_id','lane_pos','speed','x','y'])
            writer.writeheader()
            action_writer=csv.writer(action_stream);action_writer.writerow(['event_id','time','action','vehicle_id','details'])
            while True:
                now=traci.simulation.getTime()
                snapshots=read_snapshots(traci)
                monitor.observe({vid:d['type_id'] for vid,d in snapshots.items()})
                for vid,d in snapshots.items():
                    if vid not in observed_vehicles:observed_vehicles[vid]=dict(vehicle_id=vid,first_seen=now,type_id=d['type_id'],planned_type_id=case['vehicle_type_assignments'].get(vid))
                collisions=traci.simulation.getCollisions()
                for c in collisions:collision_pairs.add(tuple(sorted([c.collider,c.victim])))
                session.step(now,snapshots,collisions,traci.simulation.getArrivedIDList(),traci.simulation.getStartingTeleportIDList())
                for e in case['events']:
                    state=session.controller.states[e['event_id']]
                    if state['deployed'] and not session.runtime[e['event_id']]['finished']:
                        for role in ('ego','risk'):
                            data=snapshots.get(e[role+'_id'])
                            if data is not None:
                                writer.writerow(dict(event_id=e['event_id'],role=role,**{k:data[k] for k in ('time','veh_id','type_id','road','lane_id','lane_pos','speed')},x=data['pos'][0],y=data['pos'][1]))
                for action in session.controller.drain_actions():
                    action_writer.writerow([action['event_id'],action['time'],action['action'],action.get('vehicle_id',''),json.dumps(action,ensure_ascii=False)])
                if len(session.ledger.rows)!=event_rows_written:
                    write_csv(directory/'events.csv',session.ledger.rows)
                    event_rows_written=len(session.ledger.rows)
                    stream.flush();action_stream.flush()
                if now-last_log>=5.:
                    summary=session.ledger.summary()
                    logging.info('t=%.2f effective=%d/%d completed_windows=%d avoid=%d S=%s',
                                 now,summary['N'],case['target_events'],summary['N_complete_window'],summary['Ns'],summary['S'])
                    last_log=now
                # Leave a one-step margin before SUMO's terminal time. All event
                # windows end well before this; background observation continues.
                if now>=case['end_time']-dt-1e-8 or (now>0 and traci.simulation.getMinExpectedNumber()==0):
                    status='completed';break
                if not client.tick():raise RuntimeError('TraCI step failed; restart after inspecting the first OMNeT++ error')
        session.finalize_incomplete(now,snapshots)
        exit_code=0 if session.ledger.summary()['complete'] else 2
    except KeyboardInterrupt:
        status='interrupted';error='User interrupted';exit_code=130
    except RuntimeTypeMismatch as failure:
        status='input_mismatch';error=str(failure);exit_code=4
        logging.exception('Loaded vehicle types do not match the case')
    except Exception as failure:
        status='failed';error=str(failure);exit_code=1
        logging.exception('Scene13 evaluation failed')
    finally:
        # Report partial outcomes before closing. Avoid sending cleanup commands
        # over a broken socket; pending events still get explicit failure rows.
        try:
            if status!='completed':
                session.finalize_incomplete(now,{},reason=status)
        except Exception:
            logging.exception('Unable to finalize one or more interrupted event records')
        if client is not None:client.close()
        elif status!='completed':
            try:traci.getConnection('default').close(False)
            except Exception:pass
        summary=session.ledger.summary()
        summary.update(case_id=case['case_id'],mode=args.mode,seed=case['seed'],cav_percent=case['cav_percent'],
            run_status=status,error=error,simulation_time=now,provisional=args.mode=='joint' and not bool(baseline_ids),
            penetration=case['penetration'],traffic_penetration=monitor.summary(),runtime_type_validation=monitor.validation(),
            input_hashes=case['input_hashes'],asset_hashes=case['asset_hashes'],
            collision_pairs=sorted(collision_pairs),configured_cav_percent=case['cav_percent'],
            reliability_definition='collision-free complete event observation; no red or moving requirement',
            control_definition='finite cut-in/constant-speed driver fault; red+planned-leader matched explicit braking',
            brake_decel_mps2=args.brake_decel,sample_step_s=locals().get('dt'),
            baseline_all_pairs_collided=len(summary.get('baseline_collision_ids',[]))==case['target_events'] if args.mode=='baseline' else None)
        if status!='completed':summary.update(complete=False,status='partial',baseline_accepted=False)
        summary['formal_complete']=bool(summary['complete'] and not summary['provisional'])
        (directory/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
        write_csv(directory/'events.csv',session.ledger.rows)
        write_csv(directory/'vehicles.csv',list(observed_vehicles.values()))
        logging.info('Saved %s; status=%s N=%d R=%s S=%s',directory,status,summary['N'],summary['R'],summary['S'])
    return exit_code


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode',choices=('baseline','joint'),default='joint')
    parser.add_argument('--port',type=int,required=True)
    parser.add_argument('--host',default='localhost')
    parser.add_argument('--directory',type=Path,default=DEFAULT_SOURCE)
    parser.add_argument('--case',type=Path,help='Case directory or manifest; defaults to applied live manifest')
    parser.add_argument('--baseline-report',type=Path)
    parser.add_argument('--brake-decel',type=float,default=6.)
    parser.add_argument('--output-dir',type=Path,default=RESULT_ROOT)
    args=parser.parse_args(argv)
    if not 1<=args.port<=65535 or not math.isfinite(args.brake_decel) or args.brake_decel<=0:
        parser.error('Invalid port or brake deceleration')
    logging.basicConfig(level=logging.INFO,format='%(asctime)s [%(levelname)s] %(message)s',datefmt='%H:%M:%S')
    try:return run(args)
    except (ValueError,OSError,KeyError) as error:
        logging.error('Input validation failed before connecting: %s',error)
        return 4


if __name__=='__main__':sys.exit(main())
