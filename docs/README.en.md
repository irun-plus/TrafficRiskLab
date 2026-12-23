![TrafficRiskLab](overview.svg)

# TrafficRiskLab

[中文主页](../README.md) · [Scenario index](experiments.md) · [MIT](../LICENSE)

How much space does a two-second delay cost? Run the same pair of vehicles twice on a synthetic road. Only the follower's response time changes.

Install Python 3.10+ and [Eclipse SUMO](https://sumo.dlr.de/docs/Downloads.php). Put SUMO's bin directory on PATH and set SUMO_HOME to its installation directory. The demo loads TraCI from SUMO_HOME/tools or the Python environment.

```bash
git clone https://github.com/irun-plus/TrafficRiskLab.git
cd TrafficRiskLab
python demo/compare.py
```

Use `--gui` to watch both runs. The script creates a fresh timestamped folder under `demo/runs/` containing the two traces and a JSON summary.

![Minimum following gap by response delay](gap.svg)

At 2 seconds the leader starts slowing from 20 to 5 m/s over 3 seconds. With an initial gap of 27 m, SUMO 1.27.0 reported contact at 5.45 s for the 2.5 s delay. The 0.5 s case retained 19.5 m of clearance through the 10 s observation window. These are imposed speed profiles with normal safeguards overridden in simulation. They do not predict real-world crash rates.

## Further experiments

- `sumo -c scene6/collect_accident_data_rou/simulation.sumocfg` runs the pedestrian crossing.
- `python scene11/control_yield.py --nogui` exercises yielding on a narrow road.
- `python scene12/risk_left_collision.py --no-gui` stages four intentional junction conflicts.

The remaining scenarios are research scripts and templates. Supply your own compatible maps, traffic, CARLA worlds and communication services where applicable. No field data or private maps are bundled. See the [third-party notices](../THIRD_PARTY_NOTICES.md).
