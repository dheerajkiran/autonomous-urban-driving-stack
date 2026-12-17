"""SUMO pedestrian network, walking trips and live snapshots."""

from collections import defaultdict
from math import radians
from pathlib import Path
import random
import subprocess
import tempfile


def walking_network(source: Path, width: float) -> Path:
    """Upgrade existing road caches without changing the original map."""
    target = source.with_name(f"{source.stem}.walk-{width:g}.xml")
    if target.exists() and target.stat().st_mtime_ns >= source.stat().st_mtime_ns:
        return target
    with tempfile.TemporaryDirectory(dir=source.parent) as work:
        output = Path(work) / "walking.net.xml"
        result = subprocess.run([
            "netconvert", "--sumo-net-file", str(source), "--output-file", str(output),
            "--sidewalks.guess", "--sidewalks.guess.max-speed", "22",
            "--default.sidewalk-width", str(width), "--crossings.guess", "--walkingareas",
            "--offset.disable-normalization", "--junctions.corner-detail", "5",
            "--junctions.internal-link-detail", "8",
        ], capture_output=True, text=True, timeout=300)
        if result.returncode:
            raise RuntimeError(result.stderr[-800:])
        output.replace(target)
    return target


def crossing_link(edge):
    for area in edge.getIncoming():
        for link in area.getConnections(edge):
            if link.getTLSID() and link.getTLLinkIndex() >= 0:
                return link.getTLSID(), link.getTLLinkIndex(), link.getTLLinkIndex2()
    return None


def roadside(edge):
    """Require a dedicated pedestrian lane beside a drivable road."""
    return (not edge.getFunction() and edge.allows("passenger")
            and any(lane.allows("pedestrian") and not lane.allows("passenger")
                    for lane in edge.getLanes()))


def sidewalk_end(area, distance):
    """Pick an adjacent sidewalk and measure from the corner in either direction."""
    candidates = []
    for edges, at_end in ((area.getIncoming(), True), (area.getOutgoing(), False)):
        for edge in edges:
            if not roadside(edge) or edge.getLength() < 4:
                continue
            length = edge.getLength()
            offset = min(distance, length - 1)
            candidates.append((length, edge.getID(), length - offset if at_end else offset))
    return max(candidates)[1:] if candidates else None


def corner_signals(node, crossings, sidewalks):
    """Group split crossings by road arm and mount their faces at outer corners."""
    from math import atan2, cos, degrees, radians, sin
    from shapely.geometry import Point, box
    from shapely.ops import nearest_points

    cx, cy = node.getCoord()
    # Incoming and outgoing carriageways on the same arm share a bearing.
    arms = {}
    for edge in node.getIncoming() + node.getOutgoing():
        if edge.getFunction() or not edge.allows("passenger"):
            continue
        shape = edge.getShape()
        if edge.getToNode() == node:
            shape = shape[::-1]
        x, y = shape[0]
        angle = degrees(atan2(shape[1][1] - y, shape[1][0] - x)) % 360
        key = next((a for a in arms if abs((angle - a + 180) % 360 - 180) < 32), angle)
        arms.setdefault(key, [])
    if len(arms) < 3:
        return []

    def projection(point, angle):
        x, y = point
        return (x - cx) * cos(radians(angle)) + (y - cy) * sin(radians(angle))

    for shape, signal in crossings:
        x, y = shape[0]
        u, v = shape[-1]
        normal = degrees(atan2(u - x, y - v))
        if projection(((x + u) / 2, (y + v) / 2), normal) < 0:
            normal += 180
        arm = min(arms, key=lambda a: abs((normal - a + 180) % 360 - 180))
        if abs((normal - arm + 180) % 360 - 180) > 35:
            continue
        name, forward, reverse = signal
        arms[arm].extend([(shape[0], name, reverse if reverse >= 0 else forward),
                          (shape[-1], name, forward)])

    local = sidewalks.intersection(box(cx - 65, cy - 65, cx + 65, cy + 65)).buffer(-0.22)
    if local.is_empty:
        return []
    posts = []
    angles = sorted(arms)
    for a, b in zip(angles, angles[1:] + angles[:1]):
        gap = (b - a) % 360
        if not 40 <= gap <= 140:
            continue
        faces = []
        ends = []
        for arm, side in ((a, 90), (b, -90)):
            if not arms[arm]:
                continue
            # Only the outermost end serves this corner, never a refuge island.
            point, name, index = max(arms[arm], key=lambda item: projection(item[0], arm + side))
            if projection(point, arm + side) <= 0:
                continue
            ends.append(point)
            faces.append([name, index, radians(arm - side)])
        if not ends:
            continue
        mid = radians(a + gap / 2)
        target = Point(sum(x for x, _ in ends) / len(ends) + cos(mid),
                       sum(y for _, y in ends) / len(ends) + sin(mid))
        pole = nearest_points(target, local)[1]
        if (target.distance(pole) > 5 or projection(pole.coords[0], a + 90) < 1
                or projection(pole.coords[0], b - 90) < 1):
            continue
        posts.append({"position": pole.coords[0], "faces": faces})
    return posts


class Pedestrians:
    def __init__(self, net, count, width=1.5):
        self.width = width
        self.count = count
        self.crossings = {}
        self.links = defaultdict(set)
        self.walkways = []
        self.clearance = {}
        self.trips = []
        self.serial = 0
        self.serial_offset = 0
        self.next_spawn = 0
        self.next_update = 0
        self.subscribed = set()
        self._footpaths = None
        for edge in net.getEdges():
            kind = edge.getFunction()
            if kind == "crossing":
                signal = crossing_link(edge)
                self.crossings[edge.getID()] = (edge, signal)
                if signal:
                    name, index, other = signal
                    self.links[name].add(index)
                    if other >= 0:
                        self.links[name].add(other)
            elif kind == "walkingarea":
                if any(roadside(e) for e in [*edge.getIncoming(), *edge.getOutgoing()]):
                    self.walkways.append((edge, edge.getLane(0)))
            elif roadside(edge):
                for lane in edge.getLanes():
                    if lane.allows("pedestrian") and not lane.allows("passenger"):
                        self.walkways.append((edge, lane))

    def scene(self, edges, pavement):
        """Use the same sidewalks for rendering and SUMO's pedestrian router."""
        from shapely.geometry import LineString, Polygon, box
        from shapely.ops import unary_union
        from shapely.strtree import STRtree

        points = [point for edge in edges for point in edge.getShape()]
        route = LineString(points)
        xmin, ymin, xmax, ymax = route.bounds

        def nearby(shape):
            return any(xmin - 110 <= x <= xmax + 110 and ymin - 110 <= y <= ymax + 110 for x, y in shape)

        paths = []
        centerlines = {}
        corners = []
        foot_trips = []
        for edge, lane in self.walkways:
            shape = lane.getShape()
            if not nearby(shape):
                continue
            if edge.getFunction() == "walkingarea" and len(shape) >= 3:
                corners.append(Polygon(shape).convex_hull)
            elif len(shape) >= 2:
                path = LineString(shape)
                centerlines[edge.getID()] = path
                paths.append(path.buffer(lane.getWidth() / 2, cap_style=2))
                if not edge.getFunction() and edge.getLength() >= 25:
                    distance = route.distance(path)
                    if distance < 45:
                        foot_trips.append((distance, (edge.getID(), 1),
                                           (edge.getID(), edge.getLength() - 1), None))

        markings = []
        junctions = defaultdict(list)
        trips = []
        for edge, signal in self.crossings.values():
            shape = edge.getLane(0).getShape()
            if not nearby(shape) or len(shape) < 2:
                continue
            # netconvert also creates crossings of rail and foot-only edges.
            line = LineString(shape)
            if not any(e.allows("passenger") for e in edge.getCrossingEdges()):
                continue
            markings.append({"shape": shape, "width": edge.getLane(0).getWidth(),
                             "signal": signal})
            if signal:
                junctions[edge.getFromNode()].append((shape, signal))
            if not signal or signal[0] not in self.clearance:
                continue
            distance = route.distance(line)
            if distance > 60:
                continue
            for a in edge.getIncoming():
                for b in edge.getOutgoing():
                    start, end = sidewalk_end(a, 10), sidewalk_end(b, 22)
                    if start and end and start[0] != end[0]:
                        trips.append((distance, start, end, edge.getID()))
        # Keep people on the footpaths even on routes with no traffic lights.
        self.serial_offset = self.serial
        self.next_spawn = 0
        # Follow the actual curb instead of drawing each irregular SUMO
        # waiting-area outline as an independent slab of concrete.
        corridor = unary_union(paths + corners).buffer(3.0)
        road = pavement.intersection(box(xmin - 125, ymin - 125, xmax + 125, ymax + 125))
        curb = road.buffer(self.width).difference(road).intersection(corridor)
        sidewalks = curb.buffer(-0.35).buffer(0.35).difference(pavement)
        # Discard isolated scraps left at small traffic islands.
        sidewalks = unary_union([part for part in getattr(sidewalks, "geoms", [sidewalks])
                                 if part.area >= 2 * self.width])
        sidewalks = sidewalks.simplify(0.025).difference(pavement)
        inset = sidewalks.buffer(-0.24)
        self._footpaths = STRtree(list(getattr(inset, "geoms", [inset])))
        # A sidewalk trip must actually run along the visible curb. Exclude
        # disconnected segments and lane transitions cutting across asphalt.
        walkable = sidewalks.buffer(0.45)
        valid = {name for name, path in centerlines.items() if walkable.covers(path)}
        candidates = sorted(trips) + sorted(foot_trips)
        self.trips = [trip for trip in candidates if trip[1][0] in valid and trip[2][0] in valid]
        self.trips = self.trips[:max(self.count, len(trips))]
        posts = [post for node, links in junctions.items()
                 for post in corner_signals(node, links, sidewalks)]
        return sidewalks, markings, posts

    def _spawn(self, traci, ids):
        available = self.count - len(ids)
        if available <= 0 or not self.trips:
            return
        # Spread walkers across the route, alternating direction on later trips.
        for _ in range(min(available, 4)):
            cycle, i = divmod(self.serial - self.serial_offset, len(self.trips))
            _, start, end, crossing = self.trips[i]
            if cycle % 2:
                start, end = end, start
            self.serial += 1
            pid = f"walker_{self.serial}"
            traci.person.add(pid, start[0], start[1])
            # Supply the crossing explicitly. With only the endpoint edges
            # SUMO can choose a shortcut across an uncontrolled side street.
            route = [start[0], crossing, end[0]] if crossing else [start[0]]
            traci.person.appendWalkingStage(pid, route, end[1], speed=random.uniform(1.25, 1.65))

    def sidewalk_position(self, x, y):
        """Keep the full body on the sidewalk while waiting or walking."""
        from shapely.geometry import Point
        from shapely.ops import nearest_points

        point = Point(x, y)
        index = self._footpaths.nearest(point)
        if index is None:
            return None
        path = self._footpaths.geometries[index]
        # A previous mission may still have walkers outside this scene.
        if path.distance(point) > 3.0:
            return None
        if path.covers(point):
            return x, y
        return nearest_points(point, path)[1].coords[0]

    def step(self, traci):
        if not self.trips and not self.subscribed:
            return None
        now = traci.simulation.getTime()
        if now < self.next_update:
            return None
        self.next_update = now + 0.099
        tc = traci.constants
        ids = set(traci.person.getIDList())
        if now >= self.next_spawn:
            self._spawn(traci, ids)
            self.next_spawn = now + 1
        for pid in ids - self.subscribed:
            traci.person.subscribe(pid, [tc.VAR_POSITION, tc.VAR_ANGLE, tc.VAR_SPEED, tc.VAR_ROAD_ID])
        self.subscribed = ids
        walkers = []
        occupied = set()
        for pid, values in traci.person.getAllSubscriptionResults().items():
            if pid not in ids or tc.VAR_POSITION not in values:
                continue
            x, y = values[tc.VAR_POSITION]
            crossing = self.crossings.get(values[tc.VAR_ROAD_ID])
            if not crossing and self._footpaths is not None:
                position = self.sidewalk_position(x, y)
                if position is None:
                    continue
                x, y = position
            if crossing and crossing[1]:
                occupied.add(crossing[1][0])
            walkers.append({"id": pid, "x": x, "y": y, "speed": values[tc.VAR_SPEED],
                            "heading": radians(90 - values[tc.VAR_ANGLE])})
        # A slow walker can outlast the nominal all-red clearance interval.
        lights = traci.trafficlight
        for name in occupied:
            if (name in self.clearance and lights.getPhase(name) == self.clearance[name]
                    and lights.getNextSwitch(name) - now < 1):
                lights.setPhaseDuration(name, 2)
        return {"time": now, "people": walkers}
