"""Scene13 synthetic cut-in fault and warning handover; never starts a simulator."""
import math


class RiskController:
    def __init__(self, events, api, mode='joint', decel=6.0):
        if mode not in ('joint', 'baseline') or not math.isfinite(decel) or decel <= 0:
            raise ValueError('Invalid risk control mode or brake deceleration')
        self.events, self.api, self.mode, self.decel = events, api, mode, decel
        self.states = {e['event_id']: dict(deployed=False, expired=False, deploy_time=None,
                         warning_time=None, ego_control='waiting', risk_released=False,
                         fault_released=False, original={}, reason='waiting') for e in events}
        self.intervened = set()  # Permanent ownership: never reinject a warned vehicle.
        self.actions = []

    def record(self, e, now, action, vehicle='', **extra):
        self.actions.append(dict(event_id=e['event_id'], time=now, action=action, vehicle_id=vehicle, **extra))

    def drain_actions(self):
        actions, self.actions = self.actions, []
        return actions

    def _save(self, vid):
        v = self.api.vehicle
        return dict(speed_mode=v.getSpeedMode(vid), lane_mode=v.getLaneChangeMode(vid),
                    decel=v.getDecel(vid), emergency_decel=v.getEmergencyDecel(vid),
                    max_speed_lat=v.getMaxSpeedLat(vid))

    def _restore(self, vid, saved):
        v = self.api.vehicle
        v.setSpeedMode(vid, saved['speed_mode'])
        v.setLaneChangeMode(vid, saved['lane_mode'])
        v.setDecel(vid, saved['decel'])
        v.setEmergencyDecel(vid, saved['emergency_decel'])
        v.setMaxSpeedLat(vid,saved['max_speed_lat'])
        v.setSpeed(vid, -1)

    def _can_deploy(self, e, snapshots):
        ego, risk = snapshots.get(e['ego_id']), snapshots.get(e['risk_id'])
        if ego is None or risk is None:
            return False, 'pair_not_present'
        if any(d['road'] != e['approach_edge'] for d in (ego, risk)):
            return False, 'pair_left_approach_before_deployment'
        if ego['lane_index'] != e['ego_lane'] or risk['lane_index'] != e['risk_lane']:
            return False, 'initial_lane_mismatch'
        gap = risk['lane_pos'] - risk['length'] - ego['lane_pos']
        if gap < 2.0 or abs(gap-e['gap_m']) > 2.0:
            return False, 'initial_gap_mismatch'
        if abs(ego['lane_pos']-e['ego_depart_pos']) > 3.0 or abs(risk['lane_pos']-e['risk_depart_pos']) > 3.0:
            return False, 'initial_position_mismatch'
        return True, 'deployment_ready'

    def step(self, now, snapshots):
        v = self.api.vehicle
        for e in self.events:
            s, ego, risk = self.states[e['event_id']], e['ego_id'], e['risk_id']
            if s['expired'] or now < e['start_time']:
                continue
            if not s['deployed']:
                ready, reason = self._can_deploy(e, snapshots)
                s['reason'] = reason
                if now > e['deployment_deadline']:
                    s['expired'] = True
                    self.record(e, now, 'deployment_failed', reason=reason)
                    continue
                if not ready:
                    continue
                s['original'] = {vid:self._save(vid) for vid in (ego, risk)}
                # Fixed finite-duration driver fault: the baseline and joint use
                # identical commands up to receipt of an actual architecture warning.
                for vid, speed in ((risk, e['risk_speed']), (ego, e['ego_speed'])):
                    v.setSpeedMode(vid, 0)
                    v.setLaneChangeMode(vid, 0)
                    v.setSpeed(vid, speed)
                v.setMaxSpeedLat(risk,e.get('risk_max_speed_lat',3.5))
                v.changeLane(risk, e['ego_lane'], e['risk_hold_s'])
                v.setColor(risk, (0, 255, 0, 255))
                s.update(deployed=True, deploy_time=now, ego_control='fault', reason='forced_cut_in')
                self.record(e, now, 'deploy', ego, risk_id=risk,
                            gap_m=snapshots[risk]['lane_pos']-snapshots[risk]['length']-snapshots[ego]['lane_pos'])
            if ego in snapshots and self.mode == 'joint' and ego not in self.intervened:
                color = v.getColor(ego)
                leader = v.getLeader(ego, 100.)
                red = len(color) >= 3 and color[0] >= 250 and color[1] <= 5 and color[2] <= 5
                if red and leader and leader[0] == risk:
                    speed = max(0., float(v.getSpeed(ego)))
                    duration = max(float(self.api.simulation.getDeltaT()), speed/self.decel)
                    self.intervened.add(ego)
                    s.update(warning_time=now, ego_control='braking', brake_end=now+duration)
                    v.setSpeed(ego, -1)
                    v.setSpeedMode(ego, 31)
                    v.setLaneChangeMode(ego, s['original'][ego]['lane_mode'])
                    v.setEmergencyDecel(ego, max(self.decel, s['original'][ego]['emergency_decel']))
                    v.setDecel(ego, self.decel)
                    v.slowDown(ego, 0., duration)
                    self.record(e, now, 'warning_brake', ego, duration_s=duration,
                                decel_mps2=self.decel, source='SUMO red color with planned leader match')
            if not s['risk_released'] and now-s['deploy_time'] >= e['risk_hold_s']:
                if risk in snapshots:
                    self._restore(risk, s['original'][risk])
                s['risk_released'] = True
                self.record(e, now, 'risk_pulse_end', risk)
            if ego not in self.intervened and not s['fault_released'] and now-s['deploy_time'] >= e['risk_hold_s']:
                if ego in snapshots:
                    self._restore(ego, s['original'][ego])
                s['fault_released'] = True
                s['ego_control'] = 'natural'
                self.record(e, now, 'fault_pulse_end', ego)
            if ego in snapshots and s['ego_control'] in ('braking', 'holding'):
                if s['ego_control'] == 'braking' and now >= s['brake_end']-1e-8:
                    # Explicit zero prevents the old 0.105m/s versus 0.1m/s trap.
                    v.setSpeed(ego, 0.)
                    s['ego_control'] = 'holding'
                    self.record(e, now, 'hold', ego)
                if s['ego_control'] == 'holding':
                    leader = v.getLeader(ego, 100.)
                    safe = not leader or not leader[0]
                    if not safe:
                        lead = snapshots.get(leader[0])
                        lead_speed = lead['speed'] if lead else v.getSpeed(leader[0])
                        safe = leader[1] >= max(4., v.getMinGap(ego)) and lead_speed >= 2.
                    if safe:
                        self._restore(ego, s['original'][ego])
                        s['ego_control'] = 'resumed'
                        self.record(e, now, 'resume', ego)

    def finish_event(self, event_id, now, snapshots):
        e = next(e for e in self.events if e['event_id'] == event_id)
        s = self.states[event_id]
        if s['deployed']:
            for vid in (e['ego_id'], e['risk_id']):
                if vid in snapshots:
                    self._restore(vid, s['original'][vid])
        s['expired'] = True
        self.record(e, now, 'event_control_closed')
