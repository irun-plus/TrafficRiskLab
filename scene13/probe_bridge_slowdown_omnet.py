"""Random in-bridge braking probe. Never launches SUMO/OMNeT++ or paints red.

Use one client only: this entry replaces the cut-in evaluator for this trial.
Results diagnose risk/warnings and do not enter the official composite scores.
"""
import argparse
from datetime import datetime
import json
import logging
import math
import os
from pathlib import Path
import random
import sys

try:
    from .scene13_experiment import DEFAULT_SOURCE,MANIFEST_NAME,LIVE_FILES,ASSETS,load_manifest
    from .scene13_penetration import TypeMonitor
    from .risk_narrow_bridge_eval_omnet import read_snapshots,write_csv
except ImportError:
    from scene13_experiment import DEFAULT_SOURCE,MANIFEST_NAME,LIVE_FILES,ASSETS,load_manifest
    from scene13_penetration import TypeMonitor
    from risk_narrow_bridge_eval_omnet import read_snapshots,write_csv


class SlowdownProbe:
    def __init__(self,api,bridge_edges,mode='joint',seed=7,begin=15.,target=20,
                 reaction_delay=2.,observation_s=10.,brake_decel=6.):
        if mode not in ('joint','baseline') or target<1 or reaction_delay<0 or observation_s<=reaction_delay:
            raise ValueError('Invalid probe mode, count or timing')
        if not math.isfinite(brake_decel) or brake_decel<=0:
            raise ValueError('Brake deceleration must be positive')
        self.api,self.bridge_edges,self.mode=api,set(bridge_edges),mode
        self.rng=random.Random(seed);self.target=target;self.next_time=begin
        self.reaction_delay,self.observation_s,self.decel=reaction_delay,observation_s,brake_decel
        self.active=None;self.events=[];self.used=set();self.actions=[];self.arrived=set()

    def record(self,now,action,**fields):
        self.actions.append(dict(time=now,action=action,event_id=self.active['event_id'],**fields))

    def save(self,vid):
        v=self.api.vehicle
        return dict(speed_mode=v.getSpeedMode(vid),decel=v.getDecel(vid),emergency=v.getEmergencyDecel(vid))

    def restore(self,vid,saved):
        v=self.api.vehicle
        v.setSpeedMode(vid,saved['speed_mode']);v.setDecel(vid,saved['decel'])
        v.setEmergencyDecel(vid,saved['emergency']);v.setSpeed(vid,-1)

    def candidates(self,data):
        v=self.api.vehicle;result=[]
        for rear,following in sorted(data.items()):
            if rear in self.used or following['road'] not in self.bridge_edges or following['speed']<5.:
                continue
            leader=v.getLeader(rear,60.)
            if not leader or leader[0] not in data or leader[0] in self.used:
                continue
            front=leader[0];leading=data[front]
            if leading['road']!=following['road'] or leading['lane_id']!=following['lane_id'] or leading['speed']<4.:
                continue
            gap=leading['lane_pos']-leading['length']-following['lane_pos']
            if not 6.<=gap<=18. or leading['lane_length']-leading['lane_pos']<12.:
                continue
            color=v.getColor(rear)
            if color[0]>=250 and color[1]<=5 and color[2]<=5:
                continue  # Do not count a pre-existing red state as a new warning.
            result.append((rear,front,gap))
        return result

    def deploy(self,now,data,pair):
        rear,front,gap=pair;v=self.api.vehicle
        target=self.rng.uniform(1.,3.);hold=self.rng.uniform(3.,4.)
        duration=max(.2,(data[front]['speed']-target)/self.decel)
        closing=data[rear]['speed']-data[front]['speed']
        initial_ttc=gap/closing if closing>0 else None
        self.active=dict(event_id=len(self.events)+1,start_time=now,front_id=front,rear_id=rear,
            initial_road=data[front]['road'],initial_gap_m=gap,initial_front_speed=data[front]['speed'],
            initial_rear_speed=data[rear]['speed'],front_type=data[front].get('type_id'),rear_type=data[rear].get('type_id'),
            initial_ttc_s=initial_ttc,initial_physical_risk=initial_ttc is not None and initial_ttc<2.5,
            target_speed=target,slowdown_s=duration,hold_s=hold,front_release=now+duration+hold,
            reaction_delay_s=self.reaction_delay,observation_s=self.observation_s,
            warned=False,warning_time=None,warning_delay=None,rear_state='delayed',
            front_restored=False,front_state='decelerating',min_ttc=None,min_cloud_ttc=None,collision=False,pair_collision=False,
            lost=False,teleported=False,original={vid:self.save(vid) for vid in (front,rear)},
            observation='active')
        self.used.update((rear,front))
        v.setDecel(front,self.decel)
        v.setEmergencyDecel(front,max(self.decel,self.active['original'][front]['emergency']))
        v.slowDown(front,target,duration)
        if self.reaction_delay>0:
            v.setSpeedMode(rear,0);v.setSpeed(rear,data[rear]['speed'])
        else:self.active['rear_state']='natural'
        self.record(now,'random_front_slowdown',front_id=front,rear_id=rear,
                    target_speed=target,slowdown_s=duration,hold_s=hold,gap_m=gap)
        logging.info('[SLOWDOWN %02d] front=%s rear=%s gap=%.2fm target=%.2fm/s reaction_delay=%.2fs',
            self.active['event_id'],front,rear,gap,target,self.reaction_delay)

    def step(self,now,data,collisions=(),arrived=(),teleported=()):
        self.arrived.update(arrived)
        if self.active is None:
            if len(self.events)>=self.target or now<self.next_time:return
            excluded=set(teleported)|set(arrived)
            for collision in collisions:
                excluded.update((collision.get('collider'),collision.get('victim')) if isinstance(collision,dict)
                                else (collision.collider,collision.victim))
            choices=[pair for pair in self.candidates(data) if not set(pair[:2])&excluded]
            if not choices:return
            self.deploy(now,data,self.rng.choice(choices))
            return  # The supplied outcomes precede this step's injection commands.
        e=self.active;v=self.api.vehicle;front=e['front_id'];rear=e['rear_id']
        if {front,rear}&set(teleported):e['teleported']=True
        for vid in (front,rear):
            if vid not in data and vid not in self.arrived:e['lost']=True
        for collision in collisions:
            a=collision.get('collider') if isinstance(collision,dict) else collision.collider
            b=collision.get('victim') if isinstance(collision,dict) else collision.victim
            if {front,rear}&{a,b}:
                e['collision']=True;e['pair_collision']|={front,rear}=={a,b}
        if rear in data:
            leader=v.getLeader(rear,100.)
            match=leader and leader[0]==front and front in data
            if match:
                rel=data[rear]['speed']-data[front]['speed']
                if data[rear]['road']==data[front]['road'] and data[rear]['lane_id']==data[front]['lane_id']:
                    gap=data[front]['lane_pos']-data[front]['length']-data[rear]['lane_pos']
                else:gap=float(leader[1])+float(v.getMinGap(rear))
                if rel>0:
                    physical=max(0.,gap)/rel;cloud=max(0.,float(leader[1]))/rel
                    e['min_ttc']=physical if e['min_ttc'] is None else min(e['min_ttc'],physical)
                    e['min_cloud_ttc']=cloud if e['min_cloud_ttc'] is None else min(e['min_cloud_ttc'],cloud)
            color=v.getColor(rear)
            red=color[0]>=250 and color[1]<=5 and color[2]<=5
            if self.mode=='joint' and match and red and not e['warned']:
                e.update(warned=True,warning_time=now,warning_delay=now-e['start_time'],rear_state='braking')
                duration=max(float(self.api.simulation.getDeltaT()),v.getSpeed(rear)/self.decel)
                e['brake_end']=now+duration
                v.setSpeed(rear,-1);v.setSpeedMode(rear,31);v.setDecel(rear,self.decel)
                v.setEmergencyDecel(rear,max(self.decel,e['original'][rear]['emergency']))
                v.slowDown(rear,0.,duration)
                self.record(now,'real_rear_warning_brake',rear_id=rear,warning_delay=e['warning_delay'])
                logging.info('[WARNING %02d] rear=%s delay=%.3fs physical_TTC_min=%s',
                             e['event_id'],rear,e['warning_delay'],e['min_ttc'])
            if e['rear_state']=='delayed' and now-e['start_time']>=self.reaction_delay:
                self.restore(rear,e['original'][rear]);e['rear_state']='natural'
                self.record(now,'reaction_delay_ended',rear_id=rear)
            if e['rear_state']=='braking' and now>=e['brake_end']-1e-8:
                v.setSpeed(rear,0.);e['rear_state']='holding'
                self.record(now,'rear_stopped',rear_id=rear)
            if e['rear_state']=='holding':
                leader=v.getLeader(rear,100.);safe=not leader or not leader[0]
                if not safe:
                    ld=data.get(leader[0]);speed=ld['speed'] if ld else v.getSpeed(leader[0])
                    physical=float(leader[1])+float(v.getMinGap(rear))
                    safe=physical>=6. and speed>=2.
                if safe:
                    self.restore(rear,e['original'][rear]);e['rear_state']='resumed'
                    self.record(now,'rear_resumed',rear_id=rear)
        if (e['front_state']=='decelerating' and front in data
                and now>=e['start_time']+e['slowdown_s'] and now<e['front_release']):
            v.setSpeed(front,e['target_speed']);e['front_state']='holding'
            self.record(now,'front_target_speed_held',front_id=front,target_speed=e['target_speed'])
        if not e['front_restored'] and now>=e['front_release']:
            if front in data:self.restore(front,e['original'][front])
            e['front_restored']=True;e['front_state']='restored'
            self.record(now,'front_model_restored',front_id=front)
        if now-e['start_time']>=self.observation_s or {front,rear}.issubset(self.arrived):
            self.finish(now,data,'window_end',True)

    def finish(self,now,data,reason,complete,restore=True):
        if self.active is None:return
        e=self.active
        restore_errors=[]
        if restore:
            for vid in (e['front_id'],e['rear_id']):
                if vid in data:
                    try:
                        self.restore(vid,e['original'][vid])
                        self.record(now,'control_restored',vehicle_id=vid)
                    except Exception as failure:
                        restore_errors.append(dict(vehicle_id=vid,error=str(failure)))
                        self.record(now,'control_restore_failed',vehicle_id=vid,error=str(failure))
                        logging.error('Unable to restore %s: %s',vid,failure)
        else:self.record(now,'control_restore_skipped_connection_unavailable')
        e.update(end_time=now,complete_window=complete,observation=reason,
            restore_attempted=restore,restore_errors=restore_errors,
            physical_risk=bool(e['collision'] or (e['min_ttc'] is not None and e['min_ttc']<2.5)),
            avoided=bool(complete and not(e['collision'] or e['lost'] or e['teleported'])))
        e.pop('original')
        self.events.append(e)
        self.active=None;self.next_time=now+self.rng.uniform(5.,10.)
        logging.info('[RESULT %02d] TTC_min=%s warned=%s collision=%s complete=%s',
                     e['event_id'],e['min_ttc'],e['warned'],e['collision'],complete)

    def summary(self):
        rows=self.events
        return dict(injections=len(rows),target=self.target,target_reached=len(rows)>=self.target,
            complete_windows=sum(bool(e['complete_window']) for e in rows),
            physical_risk_events=sum(bool(e['physical_risk']) for e in rows),
            initially_risky_events=sum(bool(e['initial_physical_risk']) for e in rows),
            warned_events=sum(bool(e['warned']) for e in rows),
            warning_rate_per_injection=sum(bool(e['warned']) for e in rows)/len(rows) if rows else None,
            collision_events=sum(bool(e['collision']) for e in rows),
            collision_free_observations=sum(bool(e['avoided']) for e in rows),
            diagnostic_only=True,official_reliability_or_composite=False)


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',type=int,required=True)
    parser.add_argument('--mode',choices=('baseline','joint'),default='joint')
    parser.add_argument('--host',default='localhost')
    parser.add_argument('--directory',type=Path,default=DEFAULT_SOURCE)
    parser.add_argument('--seed',type=int,default=7)
    parser.add_argument('--events',type=int,default=20)
    parser.add_argument('--reaction-delay',type=float,default=2.,help='Synthetic driver reaction delay; 0 retains natural car following')
    parser.add_argument('--output-dir',type=Path,default=Path(__file__).resolve().parent/'slowdown_probe_results')
    args=parser.parse_args(argv)
    if not 1<=args.port<=65535 or not 1<=args.events<=20 or not math.isfinite(args.reaction_delay) or not 0<=args.reaction_delay<=4.:
        parser.error('Invalid port, event count, or reaction delay (0..4s)')
    logging.basicConfig(level=logging.INFO,format='%(asctime)s [%(levelname)s] %(message)s',datefmt='%H:%M:%S')
    try:
        manifest=load_manifest(args.directory/MANIFEST_NAME,allow_ini_revision=True)
    except (OSError,ValueError,KeyError) as error:
        logging.error('Input validation failed: %s',error);return 4
    input_validation=dict(status='diagnostic_ini_revision' if manifest.get('ini_revision') else 'matched_disk_inputs',
        case_id=manifest['case_id'],ini_revision=manifest.get('ini_revision'),running_parameters_verified=False,
        scope='Disk inputs captured for diagnosis; restart OMNeT++ after editing its configuration')
    if manifest.get('ini_revision'):
        logging.warning('scene13.ini changed: recording diagnostic case %s with an input snapshot; formal validation remains strict',
                        manifest['case_id'][:12])
    directory=args.output_dir/(args.mode+'_'+datetime.now().strftime('%Y%m%d-%H%M%S-%f'))
    directory.mkdir(parents=True,exist_ok=False)
    try:
        snapshot=directory/'case_inputs';snapshot.mkdir()
        recorded=(args.directory/MANIFEST_NAME).read_bytes()
        expected_recorded=manifest.get('ini_revision',{}).get('recorded_case_id',manifest['case_id'])
        if json.loads(recorded.decode('utf-8-sig'))['case_id']!=expected_recorded:
            raise ValueError('Input manifest changed during snapshot capture')
        (snapshot/'recorded_scene13_events.json').write_bytes(recorded)
        for name in LIVE_FILES+ASSETS:
            (snapshot/name).write_bytes((args.directory/name).read_bytes())
        (snapshot/MANIFEST_NAME).write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf-8')
        load_manifest(snapshot)  # Reject concurrent edits; the captured case must pass strict validation.
    except (OSError,ValueError,KeyError) as error:
        logging.error('Input snapshot failed: %s',error);return 4
    if os.environ.get('SUMO_HOME'):sys.path.insert(0,str(Path(os.environ['SUMO_HOME'])/'tools'))
    import traci
    try:from .risk_try import SumoClient
    except ImportError:from risk_try import SumoClient
    edges={edge for e in manifest['events'] for edge in e['route_edges'][1:-1]}
    probe=SlowdownProbe(traci,edges,args.mode,args.seed,target=args.events,reaction_delay=args.reaction_delay)
    monitor=TypeMonitor(manifest['vehicle_type_assignments'])
    logging.info('Mode=%s configured_CAV=%s%% seed=%d target=%d reaction_delay=%.2fs',
                 args.mode,manifest['cav_percent'],args.seed,args.events,args.reaction_delay)
    client=None;now=0.;data={};status='failed';error=None;code=1;last_trace=-1.;connection_broken=False
    trace=[];all_actions=[]
    try:
        client=SumoClient(host=args.host,port=args.port,client_order=1 if args.mode=='baseline' else 2,num_retries=30)
        if not client.connected:raise RuntimeError('Unable to connect to SUMO')
        dt=traci.simulation.getDeltaT()
        while True:
            now=traci.simulation.getTime();data=read_snapshots(traci)
            for d in data.values():d['lane_length']=traci.lane.getLength(d['lane_id'])
            monitor.observe({vid:d['type_id'] for vid,d in data.items()})
            probe.step(now,data,traci.simulation.getCollisions(),traci.simulation.getArrivedIDList(),traci.simulation.getStartingTeleportIDList())
            all_actions.extend(probe.actions);probe.actions=[]
            if probe.active and now-last_trace>=.1-1e-8:
                e=probe.active
                for role in ('front','rear'):
                    d=data.get(e[role+'_id'])
                    if d:trace.append(dict(d,event_id=e['event_id'],role=role))
                last_trace=now
            if probe.events and (not(directory/'events.csv').exists() or probe.active is None):
                write_csv(directory/'events.csv',probe.events)
                write_csv(directory/'actions.csv',all_actions)
            if len(probe.events)>=args.events and probe.active is None:
                status='completed';code=0;break
            if now>=manifest['end_time']-dt-1e-8 or (now>0 and traci.simulation.getMinExpectedNumber()==0):
                status='completed';code=0 if len(probe.events)>=args.events else 2;break
            if not client.tick():
                connection_broken=True
                raise RuntimeError('TraCI step failed: inspect OMNeT++ first error')
    except KeyboardInterrupt:
        status='interrupted';error='User interrupted';code=130
    except Exception as failure:
        fatal_type=getattr(getattr(traci,'exceptions',None),'FatalTraCIError',())
        connection_broken=connection_broken or isinstance(failure,fatal_type)
        error=str(failure);logging.exception('Random slowdown probe failed')
    finally:
        healthy=client is not None and client.connected and not connection_broken
        if healthy and probe.active is not None:
            try:
                now=traci.simulation.getTime();data=read_snapshots(traci)
            except Exception as failure:
                logging.warning('Unable to refresh cleanup snapshot: %s',failure)
        probe.finish(now,data,status,False,restore=healthy)
        all_actions.extend(probe.actions);probe.actions=[]
        if client is not None:client.close()
        else:
            try:traci.getConnection('default').close(False)
            except Exception:pass
        summary=probe.summary()
        summary.update(run_status=status,error=error,mode=args.mode,case_id=manifest['case_id'],
            input_validation=input_validation,input_hashes=manifest['input_hashes'],asset_hashes=manifest['asset_hashes'],
            cav_percent=manifest['cav_percent'],seed=args.seed,reaction_delay_s=args.reaction_delay,
            simulation_time=now,traffic_penetration=monitor.summary(),runtime_type_validation=monitor.validation(),
            warning_source='Actual new red state of selected rear with selected front as leader',
            paired_baseline=False,selection_note='Dynamic pairs; same seed does not ensure matched traffic across modes or penetration levels')
        write_csv(directory/'events.csv',probe.events);write_csv(directory/'trace.csv',trace)
        write_csv(directory/'actions.csv',all_actions)
        (directory/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
        logging.info('Saved %s: injections=%d warned=%d collision_events=%d',directory,summary['injections'],summary['warned_events'],summary['collision_events'])
    return code


if __name__=='__main__':sys.exit(main())
