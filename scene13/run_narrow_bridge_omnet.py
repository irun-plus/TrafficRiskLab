"""Connect as TraCI client 2 and observe the scene13 zipper bridge.

Start OMNeT++ yourself, then pass the SUMO port of that run with --port.
This script never launches SUMO, forces a lane change, or adjusts vehicle speed.
"""
import argparse
import csv
from datetime import datetime
import json
import logging
from pathlib import Path
import sys


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True, help='Actual SUMO port from this OMNeT++ launch')
    parser.add_argument('--host', default='localhost')
    parser.add_argument('--max-time', type=float, default=600.0)
    parser.add_argument('--output-dir', type=Path, default=Path(__file__).resolve().parent/'results'/'narrow_bridge')
    args = parser.parse_args(argv)
    if not 1 <= args.port <= 65535 or args.max_time <= 0:
        parser.error('port must be 1..65535 and max-time must be positive')
    # Reuse the repaired connection lifecycle, without invoking risk_try.main().
    from risk_try import SumoClient
    import traci

    logging.basicConfig(level=logging.INFO, format='%(asctime)s [%(levelname)s] %(message)s', datefmt='%H:%M:%S')
    args.output_dir.mkdir(parents=True, exist_ok=True)
    prefix = args.output_dir / datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    summary = dict(scenario='scene13_narrow_bridge', host=args.host, port=args.port,
                   status='failed', simulation_time=0.0, departed_vehicles=0, arrived_vehicles=0,
                   merged_eastbound=0, merged_westbound=0, collision_pairs=[], teleporting_vehicles=[],
                   control='SUMO native zipper; Python observation only', score_evaluation=False)
    client = None
    seen = set()
    collision_pairs = set()
    teleports = set()
    last_log = -10.0
    exit_code = 1
    try:
        client = SumoClient(host=args.host, port=args.port, client_order=2, num_retries=30)
        if not client.connected:
            raise RuntimeError('Cannot connect to this SUMO run')
        lights = list(traci.trafficlight.getIDList())
        if lights:
            raise RuntimeError('Loaded network still has traffic lights: %s; check launchd inputs' % lights)
        with prefix.with_suffix('.merge_order.csv').open('w', newline='', encoding='utf-8-sig') as stream:
            writer = csv.writer(stream)
            writer.writerow(['time_s', 'direction', 'vehicle_id', 'source_lane', 'bridge_edge'])
            while True:
                current_time = traci.simulation.getTime()
                summary['simulation_time'] = current_time
                if current_time >= args.max_time:
                    summary['status'] = 'time_limit_reached'
                    exit_code = 0
                    break
                if traci.simulation.getMinExpectedNumber() == 0:
                    summary['status'] = 'completed'
                    exit_code = 0
                    break
                if not client.tick():
                    raise RuntimeError('Simulation step failed; inspect the first OMNeT++ error and restart this run')
                current_time = traci.simulation.getTime()
                summary['simulation_time'] = current_time
                summary['departed_vehicles'] += traci.simulation.getDepartedNumber()
                summary['arrived_vehicles'] += traci.simulation.getArrivedNumber()
                for collision in traci.simulation.getCollisions():
                    collision_pairs.add(tuple(sorted([collision.collider, collision.victim])))
                teleports.update(traci.simulation.getStartingTeleportIDList())
                for vehicle in traci.vehicle.getIDList():
                    if vehicle in seen:
                        continue
                    edge = traci.vehicle.getRoadID(vehicle)
                    direction = {'-22#1': 'eastbound', '0#2': 'westbound'}.get(edge)
                    if direction is not None:
                        source_lane = vehicle.split('_lane')[-1].split('.')[0] if '_lane' in vehicle else 'unknown'
                        writer.writerow(['%.2f' % current_time, direction, vehicle, source_lane, edge])
                        seen.add(vehicle)
                        summary['merged_'+direction] += 1
                if current_time-last_log >= 5.0:
                    stream.flush()
                    logging.info('t=%.2fs entered bridge east=%d west=%d arrived=%d collision_pairs=%d',
                                 current_time, summary['merged_eastbound'], summary['merged_westbound'],
                                 summary['arrived_vehicles'], len(collision_pairs))
                    last_log = current_time
    except KeyboardInterrupt:
        summary['status'] = 'interrupted'
        exit_code = 130
        logging.info('Interrupted by user')
    except Exception as error:
        summary['error'] = str(error)
        logging.exception('Bridge run failed')
    finally:
        if client is not None:
            client.close()
        summary['collision_pairs'] = sorted(collision_pairs)
        summary['teleporting_vehicles'] = sorted(teleports)
        prefix.with_suffix('.summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8')
        logging.info('status=%s summary=%s', summary['status'], prefix.with_suffix('.summary.json'))
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
