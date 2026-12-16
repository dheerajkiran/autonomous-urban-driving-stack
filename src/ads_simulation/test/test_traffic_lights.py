import json
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock

from std_msgs.msg import String

from ads_simulation.car3d_bridge import Car3DBridge
from ads_simulation.sumo_bridge import SumoBridge
from ads_simulation.traffic_lights import far_side_distance, restrict_turnarounds, signal_phases


class TrafficLightTest(TestCase):
    def test_shared_lane_keeps_distinct_controlled_movements(self):
        def link(controller, index, direction, allowed=True):
            return SimpleNamespace(
                getTLSID=lambda: controller, getTLLinkIndex=lambda: index,
                getToLane=lambda: SimpleNamespace(allows=lambda vehicle: True),
                getDirection=lambda: direction, allows=lambda vehicle: allowed,
            )

        lane = SimpleNamespace(getOutgoing=lambda: [
            link("A", 0, "s"), link("A", 0, "s"), link("A", 3, "l"),
            link("A", 1, "t"), link("", -1, "r"), link("A", 4, "r", False),
        ])
        self.assertEqual(SumoBridge._lane_signals(lane), [["A", 0, "s"], ["A", 3, "l"]])

    def test_only_changed_phases_are_published_and_cached(self):
        traci = Mock()
        traci.constants.TL_RED_YELLOW_GREEN_STATE = 32
        bridge = SimpleNamespace(_traci=traci, _signals_pub=Mock(), _last_signals=None)
        for phase in ("Gr", "Gr", "yr", "rG"):
            traci.trafficlight.getAllSubscriptionResults.return_value = {"A": {32: phase}}
            SumoBridge._publish_signals(bridge)
        sent = bridge._signals_pub.publish.call_args_list
        self.assertEqual([json.loads(call.args[0].data)["A"] for call in sent],
                         ["Gr", "yr", "rG"])
        viewer = SimpleNamespace(_loop=None)
        Car3DBridge._on_signals(viewer, sent[-1].args[0])
        self.assertEqual(json.loads(viewer._signals_json),
                         {"type": "signals", "states": {"A": "rG"}})

    def test_scene_recentering_preserves_signal_ids(self):
        viewer = SimpleNamespace(_loop=None, _origin=(10, 20), _route_json="ready")
        lane = {"shape": [[10, 20], [11, 23]], "width": 3.2, "signals": [["X", 4, "r"]]}
        data = {"edges": [{"direction": "forward", "lanes": [lane]}]}
        Car3DBridge._on_route_lanes(viewer, String(data=json.dumps(data)))
        result = json.loads(viewer._lanes_json)["edges"][0]["lanes"][0]
        self.assertEqual(result["shape"], [[0, 0], [1, 3]])
        self.assertEqual(result["signals"], lane["signals"])

    def test_opposing_through_then_left_with_no_turnaround(self):
        node = Mock()
        node.getLinkIndex.side_effect = lambda link: link.getTLLinkIndex()
        node.areFoes.side_effect = lambda a, b: (a, b) == (4, 1)
        controller = Mock()
        controller.getID.return_value = "A"
        edges = []
        for i, start in enumerate([(-10, 0), (10, 0), (0, 10), (0, -10)]):
            edge = Mock()
            edge.getID.return_value = str(i)
            edge.getShape.return_value = [start, (0, 0)]
            edge.getToNode.return_value = node
            lane = Mock()
            edge.getLanes.return_value = [lane]
            links = []
            for j, direction in enumerate("slt"):
                link = Mock()
                link.getTLSID.return_value = "A"
                link.getTLLinkIndex.return_value = 3 * i + j
                link.getDirection.return_value = direction
                links.append(link)
            lane.getOutgoing.return_value = links
            edges.append(edge)
        controller.getEdges.return_value = edges
        stages = signal_phases(controller, [SimpleNamespace(state="r" * 12)])
        self.assertEqual([s for _, s in stages[::3]], [
            "GrrGrrrrrrrr", "rGrrgrrrrrrr", "rrrrrrGrrGrr", "rrrrrrrGrrGr"])
        self.assertEqual(stages[1][1], "yrryrrrrrrrr")
        self.assertEqual(stages[2][1], "r" * 12)

    def test_far_curb_and_routing(self):
        edge, straight, reverse = Mock(), Mock(), Mock()
        edge.getShape.return_value = [(0, 0), (10, 0)]
        straight.getShape.return_value = [(49, 2), (100, 2)]
        reverse.getShape.return_value = [(10, 3), (0, 3)]
        edge.getToNode.return_value.getOutgoing.return_value = [straight, reverse]
        self.assertEqual(far_side_distance(edge), 37)
        edge.getOutgoing.return_value = {
            straight: [SimpleNamespace(getTLSID=lambda: "A", getDirection=lambda: "s")],
            reverse: [SimpleNamespace(getTLSID=lambda: "A", getDirection=lambda: "t")],
        }
        restrict_turnarounds([edge])
        self.assertEqual(list(edge.getOutgoing()), [straight])
