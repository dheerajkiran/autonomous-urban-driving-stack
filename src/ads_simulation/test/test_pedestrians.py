import json
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock

from std_msgs.msg import String

from ads_simulation.car3d_bridge import Car3DBridge
from ads_simulation.pedestrians import Pedestrians, sidewalk_end
from ads_simulation.traffic_lights import signal_phases


class PedestrianTest(TestCase):
    def test_walk_phase_excludes_vehicles_and_clears_before_green(self):
        controller, edge, lane, link = Mock(), Mock(), Mock(), Mock()
        controller.getID.return_value = link.getTLSID.return_value = "A"
        controller.getEdges.return_value = [edge]
        edge.getLanes.return_value = [lane]
        edge.getShape.return_value = [(0, 0), (10, 0)]
        lane.getOutgoing.return_value = [link]
        link.getDirection.return_value = "s"
        link.getTLLinkIndex.return_value = 0
        original = [SimpleNamespace(state="GGGr", duration=20),
                    SimpleNamespace(state="rrrG", duration=5)]
        phases = signal_phases(controller, original, {1, 2})
        self.assertEqual(phases[0], (21, "Grrr"))
        self.assertIn((5, "rrrG"), phases)
        self.assertEqual(phases[-3:], [(4, "rrrr"), (10, "rGGr"), (4, "rrrr")])
        self.assertTrue(all(state[1:3] == "rr" for _, state in phases[:-2]))

    def test_corner_distance_and_explicit_crossing_in_both_directions(self):
        area, edge = Mock(), Mock()
        edge.getFunction.return_value = ""
        lane = Mock()
        lane.allows.side_effect = lambda cls: cls == "pedestrian"
        edge.getLanes.return_value = [lane]
        edge.getLength.return_value = 30
        edge.getID.return_value = "in"
        area.getIncoming.return_value = [edge]
        area.getOutgoing.return_value = []
        start = sidewalk_end(area, 8)
        self.assertEqual(start, ("in", 22))
        edge.allows.side_effect = lambda cls: cls in {"tram", "pedestrian"}
        self.assertIsNone(sidewalk_end(area, 8))
        people = Pedestrians(Mock(getEdges=lambda: []), 2)
        people.trips = [(0, start, ("out", 12), ":A_c0")]
        sim = Mock()
        people._spawn(sim, set())
        self.assertEqual([call.args[1] for call in sim.person.appendWalkingStage.call_args_list],
                         [["in", ":A_c0", "out"], ["out", ":A_c0", "in"]])

    def test_slow_pedestrian_extends_only_occupied_clearance(self):
        people = Pedestrians(Mock(getEdges=lambda: []), 0)
        people.crossings = {":A_c0": (None, ("A", 4, -1))}
        people.clearance = {"A": 7}
        people.subscribed = {"p"}
        sim = Mock()
        sim.constants = SimpleNamespace(VAR_POSITION=1, VAR_ANGLE=2, VAR_SPEED=3, VAR_ROAD_ID=4)
        sim.simulation.getTime.return_value = 50
        sim.person.getIDList.return_value = ["p"]
        sim.person.getAllSubscriptionResults.return_value = {
            "p": {1: (11, 23), 2: 90, 3: 0.8, 4: ":A_c0"}}
        sim.trafficlight.getPhase.return_value = 7
        sim.trafficlight.getNextSwitch.return_value = 50.5
        snap = people.step(sim)
        sim.trafficlight.setPhaseDuration.assert_called_once_with("A", 2)
        viewer = SimpleNamespace(_route_json="ready", _origin=(10, 20), _loop=None)
        Car3DBridge._on_people(viewer, String(data=json.dumps(snap)))
        walker = json.loads(viewer._people_json)["people"][0]
        self.assertEqual((walker["x"], walker["y"], walker["heading"]), (1, 3, 0))
        sim.simulation.getTime.return_value = 51
        sim.person.getIDList.return_value = []
        self.assertEqual(people.step(sim)["people"], [])
        sim.trafficlight.setPhaseDuration.assert_called_once()

    def test_split_crossings_share_corner_poles_and_skip_medians(self):
        from shapely.geometry import Point, box
        from ads_simulation.pedestrians import corner_signals

        node = Mock()
        node.getCoord.return_value = (0, 0)
        node.getIncoming.return_value = []
        arms = []
        crossings = []
        for i, (x, y) in enumerate([(1, 0), (0, 1), (-1, 0), (0, -1)]):
            edge = Mock()
            edge.getFunction.return_value = ""
            edge.getShape.return_value = [(6*x, 6*y), (12*x, 12*y)]
            arms.append(edge)
            for j, offset in enumerate([-5, 0]):
                shape = [(6*x - d*y, 6*y + d*x) for d in (offset, offset + 5)]
                crossings.append((shape, ("A", 2*i + j, -1)))
        node.getOutgoing.return_value = arms
        road = box(-5, -20, 5, 20).union(box(-20, -5, 20, 5))
        sidewalks = box(-20, -20, 20, 20).difference(road)
        posts = corner_signals(node, crossings, sidewalks)
        self.assertEqual(len(posts), 4)
        for post in posts:
            self.assertTrue(sidewalks.contains(Point(post["position"])))
            self.assertEqual(len(post["faces"]), 2)
        node.getOutgoing.return_value = arms[::2]
        self.assertFalse(corner_signals(node, crossings, sidewalks))

    def test_curb_excludes_road_and_irregular_waiting_area_tips(self):
        from shapely.geometry import Point, box

        edge = Mock()
        edge.getFunction.return_value = ""
        edge.getShape.return_value = [(0, 0), (40, 0)]
        edge.getLength.return_value = 40
        edge.getID.return_value = "road"
        lane = Mock()
        lane.getShape.return_value = [(0, 3.75), (40, 3.75)]
        lane.getWidth.return_value = 1.5
        area = Mock()
        area.getFunction.return_value = "walkingarea"
        corner = Mock()
        corner.getShape.return_value = [(15, 2), (18, 2), (17, 8)]
        people = Pedestrians(Mock(getEdges=lambda: []), 3)
        people.walkways = [(edge, lane), (area, corner)]
        road = box(-10, -3, 50, 3)
        sw, _, _ = people.scene([edge], road)
        self.assertEqual(sw.intersection(road).area, 0)
        self.assertFalse(sw.contains(Point(17, 7)))
        self.assertTrue(sw.covers(Point(17, 3.75)))
        waiting = Point(people.sidewalk_position(17, 2.95))
        self.assertGreater(waiting.distance(road), 0.23)
        self.assertIsNone(people.sidewalk_position(100, 100))
