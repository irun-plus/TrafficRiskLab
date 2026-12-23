import importlib
import sys
import types
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path


SCENE_DIR = Path(__file__).resolve().parent
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))


class FakeTraCIException(Exception):
    pass


def install_fake_traci():
    fake = types.SimpleNamespace()
    fake_exceptions = types.ModuleType("traci.exceptions")
    fake_exceptions.TraCIException = FakeTraCIException
    fake_exceptions.FatalTraCIError = FakeTraCIException
    fake.exceptions = fake_exceptions
    fake.TraCIException = FakeTraCIException
    sys.modules["traci"] = fake
    sys.modules["traci.exceptions"] = fake_exceptions
    return fake


class RichFakeVehicle:
    def __init__(self, states):
        self.states = states
        self.commands = []

    def getIDList(self):
        return list(self.states)

    def getPosition(self, veh_id):
        return (self.states[veh_id]["x"], self.states[veh_id].get("y", 0.0))

    def getLateralLanePosition(self, veh_id):
        return self.states[veh_id]["lat"]

    def getColor(self, veh_id):
        return self.states[veh_id]["color"]

    def getRoadID(self, veh_id):
        return self.states[veh_id].get("road", "")

    def getLaneID(self, veh_id):
        return self.states[veh_id].get("lane", "")

    def getSpeed(self, veh_id):
        return self.states[veh_id].get("speed", 0.0)

    def setLaneChangeMode(self, veh_id, mode):
        self.commands.append(("laneChangeMode", veh_id, mode))

    def setSpeedMode(self, veh_id, mode):
        self.commands.append(("speedMode", veh_id, mode))

    def setSpeed(self, veh_id, speed):
        self.commands.append(("speed", veh_id, speed))
        self.states[veh_id]["speed"] = speed

    def changeSublane(self, veh_id, offset):
        offset = round(offset, 3)
        self.commands.append(("changeSublane", veh_id, offset))
        self.states[veh_id]["lat"] += offset


def controller_states(red=False, we_x=20.0, ew_x=65.0):
    main_color = (255, 0, 0, 255) if red else (20, 80, 255, 255)
    return {
        "parked_1": {"x": 47.0, "lat": -1.55, "color": (120, 120, 120, 255), "road": "WE", "lane": "WE_0"},
        "parked_2": {"x": 53.0, "lat": -1.55, "color": (120, 120, 120, 255), "road": "WE", "lane": "WE_0"},
        "parked_3": {"x": 59.0, "lat": -1.55, "color": (120, 120, 120, 255), "road": "WE", "lane": "WE_0"},
        "west_east_main": {"x": we_x, "lat": 1.55, "color": main_color, "road": "WE", "lane": "WE_0"},
        "east_west_main": {"x": ew_x, "lat": -1.55, "color": main_color, "road": "EW", "lane": "EW_0"},
    }


class ControlYieldOmnetTests(unittest.TestCase):
    def setUp(self):
        install_fake_traci()
        sys.modules.pop("control_yield_omnet", None)
        self.module = importlib.import_module("control_yield_omnet")

    def test_default_external_traci_parameters_match_scene11_omnet_config(self):
        args = self.module.parse_args([])

        self.assertEqual(args.host, "localhost")
        self.assertEqual(args.port, 9999)
        self.assertEqual(args.client_order, 2)
        self.assertEqual(args.end, 80.0)
        self.assertEqual(args.trace, Path(self.module.DEFAULT_TRACE))

    def test_configure_vehicle_restores_native_sumo_control(self):
        class FakeVehicle:
            def __init__(self):
                self.commands = []

            def setLaneChangeMode(self, veh_id, mode):
                self.commands.append(("laneChangeMode", veh_id, mode))

            def setSpeedMode(self, veh_id, mode):
                self.commands.append(("speedMode", veh_id, mode))

            def setSpeed(self, veh_id, speed):
                self.commands.append(("speed", veh_id, speed))

        fake_vehicle = FakeVehicle()
        self.module.traci.vehicle = fake_vehicle

        self.module.configure_vehicle("west_east_main")

        self.assertIn(("laneChangeMode", "west_east_main", self.module.NATIVE_LANE_CHANGE_MODE), fake_vehicle.commands)
        self.assertIn(("speedMode", "west_east_main", self.module.NATIVE_SPEED_MODE), fake_vehicle.commands)
        self.assertIn(("speed", "west_east_main", -1.0), fake_vehicle.commands)

    def test_plain_xml_network_uses_overlapping_sublane_edges_without_opposite_neighbors(self):
        edge_tree = ET.parse(SCENE_DIR / "collect_accident_data_rou" / "road.edg.xml")
        edges = {edge.attrib["id"]: edge for edge in edge_tree.getroot().findall("edge")}

        self.assertEqual(edges["WE"].attrib["numLanes"], "1")
        self.assertEqual(edges["EW"].attrib["numLanes"], "1")
        self.assertEqual(edges["WE"].attrib["width"], "6.40")
        self.assertEqual(edges["EW"].attrib["width"], "6.40")
        self.assertIsNone(edges["WE"].find("neigh"))
        self.assertIsNone(edges["EW"].find("neigh"))

    def test_parked_vehicles_are_obstacles_on_west_east_lane(self):
        route_tree = ET.parse(SCENE_DIR / "collect_accident_data_rou" / "sumo.rou1.xml")
        vehicles = {vehicle.attrib["id"]: vehicle for vehicle in route_tree.getroot().findall("vehicle")}
        expected_positions = {"parked_1": "47.0", "parked_2": "53.0", "parked_3": "59.0"}

        for veh_id in ("parked_1", "parked_2", "parked_3"):
            self.assertEqual(vehicles[veh_id].attrib["route"], "route_WE")
            self.assertEqual(vehicles[veh_id].attrib["departLane"], "0")
            self.assertEqual(vehicles[veh_id].attrib["departPos"], expected_positions[veh_id])
            self.assertEqual(vehicles[veh_id].attrib["departPosLat"], "-1.55")
            stop = vehicles[veh_id].find("stop")
            self.assertIsNotNone(stop)
            self.assertEqual(stop.attrib["lane"], "WE_0")
            self.assertEqual(stop.attrib["endPos"], expected_positions[veh_id])
            self.assertEqual(stop.attrib["parking"], "false")

        self.assertEqual(vehicles["west_east_main"].attrib["departPosLat"], "1.55")
        self.assertEqual(vehicles["east_west_main"].attrib["departPosLat"], "-1.55")

        west_stop = vehicles["west_east_main"].find("stop")
        self.assertIsNotNone(west_stop)
        self.assertEqual(west_stop.attrib["lane"], "WE_0")
        self.assertEqual(west_stop.attrib["endPos"], "58.0")
        self.assertEqual(west_stop.attrib["duration"], "1000")

        east_stop = vehicles["east_west_main"].find("stop")
        self.assertIsNotNone(east_stop)
        self.assertEqual(east_stop.attrib["lane"], "EW_0")
        self.assertEqual(east_stop.attrib["endPos"], "41.5")
        self.assertEqual(east_stop.attrib["duration"], "1000")

    def test_route_contains_only_core_risk_scene_vehicles(self):
        route_tree = ET.parse(SCENE_DIR / "collect_accident_data_rou" / "sumo.rou1.xml")
        vehicle_ids = [vehicle.attrib["id"] for vehicle in route_tree.getroot().findall("vehicle")]

        self.assertEqual(
            vehicle_ids,
            ["parked_1", "parked_2", "parked_3", "west_east_main", "east_west_main"],
        )

    def test_vehicle_model_uses_sublane_without_sumo_opposite_overtaking(self):
        type_tree = ET.parse(SCENE_DIR / "collect_accident_data_rou" / "carlavtypes.rou.xml")
        audi = next(vtype for vtype in type_tree.getroot().findall("vType") if vtype.attrib["id"] == "vehicle.audi.a2")
        self.assertEqual(audi.attrib["laneChangeModel"], "SL2015")
        self.assertNotIn("lcOpposite", audi.attrib)

        cfg_tree = ET.parse(SCENE_DIR / "collect_accident_data_rou" / "simulation.sumocfg")
        self.assertIsNone(cfg_tree.getroot().find("traci_server"))
        processing = cfg_tree.getroot().find("processing")
        self.assertEqual(processing.find("lateral-resolution").attrib["value"], "0.25")
        self.assertIsNone(processing.find("lanechange.duration"))

    def test_nearer_vehicle_gets_bottleneck_priority(self):
        self.assertEqual(
            self.module.choose_priority_vehicle(we_x=20.0, ew_x=95.0),
            self.module.WEST_EAST_MAIN,
        )
        self.assertEqual(
            self.module.choose_priority_vehicle(we_x=10.0, ew_x=65.0),
            self.module.EAST_WEST_MAIN,
        )
        self.assertIsNone(self.module.choose_priority_vehicle(we_x=float("nan"), ew_x=65.0))

    def test_controller_waits_until_both_main_vehicles_are_marked_red(self):
        fake_vehicle = RichFakeVehicle(controller_states(red=False))
        self.module.traci.vehicle = fake_vehicle

        controller = self.module.YieldController(hold_after_recovery=1.0)
        state = controller.step(5.0)

        self.assertEqual(state, self.module.WAITING_FOR_OMNET_RISK)
        main_lane_changes = [
            command for command in fake_vehicle.commands
            if command[0] == "changeSublane" and command[1] in {self.module.WEST_EAST_MAIN, self.module.EAST_WEST_MAIN}
        ]
        self.assertEqual(main_lane_changes, [])

    def test_red_marked_farther_vehicle_moves_to_lower_lane_and_yields(self):
        fake_vehicle = RichFakeVehicle(controller_states(red=True, we_x=20.0, ew_x=65.0))
        self.module.traci.vehicle = fake_vehicle

        controller = self.module.YieldController(hold_after_recovery=1.0)
        state = controller.step(6.0)

        self.assertEqual(state, self.module.YIELDING_TO_LOWER)
        self.assertEqual(controller.priority_vehicle, self.module.EAST_WEST_MAIN)
        self.assertEqual(controller.yielding_vehicle, self.module.WEST_EAST_MAIN)
        self.assertIn(("changeSublane", self.module.WEST_EAST_MAIN, -0.25), fake_vehicle.commands)
        self.assertIn(("speed", self.module.WEST_EAST_MAIN, 2.5), fake_vehicle.commands)

    def test_standalone_uses_same_bottleneck_priority_rule(self):
        sys.modules.pop("control_yield", None)
        standalone = importlib.import_module("control_yield")

        cases = [(20.0, 95.0), (10.0, 65.0), (float("nan"), 65.0)]
        for we_x, ew_x in cases:
            self.assertEqual(
                standalone.choose_priority_vehicle(we_x=we_x, ew_x=ew_x),
                self.module.choose_priority_vehicle(we_x=we_x, ew_x=ew_x),
            )


if __name__ == "__main__":
    unittest.main()
