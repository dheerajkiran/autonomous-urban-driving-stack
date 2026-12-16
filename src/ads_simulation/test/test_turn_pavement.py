from unittest import TestCase

from shapely.geometry import LineString, Point

from ads_simulation.sumo_bridge import SumoBridge


class TurnPavementTest(TestCase):
    def test_turn_outside_clipped_junction(self):
        junctions = [{"shape": [(0, 0), (12, 0), (12, 4), (0, 4)]}]
        turn = {"shape": [(2, 2), (4, 6), (7, 8), (11, 9)], "width": 3.2}
        exit_lane = {"shape": [(11, 9), (15, 10)], "width": 3.2}
        pavement = SumoBridge._road_footprint([{"lanes": [exit_lane]}], junctions, [[turn]])

        self.assertTrue(pavement.is_valid)
        self.assertTrue(pavement.covers(LineString(turn["shape"])))
        self.assertTrue(pavement.covers(Point(7, 8).buffer(1.5)))
        self.assertFalse(pavement.covers(Point(11, 5)))  # Preserve the median.
