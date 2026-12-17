"""Intersection rules for the passenger-car simulation."""

from math import hypot


def approach_vector(edge):
    a, b = edge.getShape()[-2:]
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = hypot(dx, dy) or 1
    return dx / length, dy / length


def far_side_distance(edge):
    """Project the far curb along this approach, leaving room for the mast."""
    x, y = edge.getShape()[-1]
    dx, dy = approach_vector(edge)
    node = edge.getToNode()
    exits = [e.getShape()[0] for e in node.getOutgoing() if e.allows("passenger")]
    depth = max(((u - x) * dx + (v - y) * dy for u, v in exits), default=0)
    return max(0, depth - min(2, depth * 0.15))


def restrict_turnarounds(edges):
    # Both routers use this sumolib adjacency map. Keep dead-end exits.
    for edge in edges:
        outgoing = edge.getOutgoing()
        if not any(link.getTLSID() or link.getDirection().lower() != "t"
                   for links in outgoing.values() for link in links):
            continue
        for dest, links in list(outgoing.items()):
            allowed = [link for link in links if link.getDirection().lower() != "t"]
            if allowed:
                outgoing[dest] = allowed
            else:
                del outgoing[dest]


def signal_phases(controller, original, crossings=()):
    """Pair opposing approaches at each junction, serving through before left."""
    size = len(original[0].state)
    approaches = {}
    road = set()
    connections = {}
    for edge in sorted(controller.getEdges(), key=lambda e: e.getID()):
        for lane in edge.getLanes():
            if not lane.allows("passenger"):
                continue
            for link in lane.getOutgoing():
                index = link.getTLLinkIndex()
                if (link.getTLSID() != controller.getID() or index < 0
                        or not link.getToLane().allows("passenger")
                        or not link.allows("passenger")):
                    continue
                road.add(index)
                connections[index] = link
                direction = link.getDirection().lower()
                if direction != "t":
                    approaches.setdefault(edge, (set(), set()))[direction == "l"].add(index)
    if not approaches or (not crossings and not any(left for _, left in approaches.values())):
        return []

    phases = []

    def add_stage(state, duration):
        phases.append((duration, state))
        phases.append((3, "".join("y" if c in "Gg" else "r" for c in state)))
        phases.append((1, "r" * size))

    # Start with the busiest through approach. Pair only near-opposites
    # on the same junction, never two adjacent arms of a skewed crossing.
    while approaches:
        first = max(approaches, key=lambda e: len(approaches[e][0]))
        through, left = approaches.pop(first)
        dx, dy = approach_vector(first)
        candidates = []
        for other in approaches:
            if other.getToNode() != first.getToNode():
                continue
            u, v = approach_vector(other)
            dot = dx * u + dy * v
            if dot < -0.85:
                candidates.append((dot, other))
        if candidates:
            opposite = min(candidates, key=lambda pair: pair[0])[1]
            straight, turns = approaches.pop(opposite)
            through.update(straight)
            left.update(turns)
        for active, duration in ((through, 21), (left, 8)):
            if active:
                state = ["r"] * size
                node = first.getToNode()
                protected = []
                for index in sorted(active):
                    # At skewed intersections opposing left paths can cross.
                    # Lowercase green lets SUMO enforce yielding there.
                    link = node.getLinkIndex(connections[index])
                    if any(node.areFoes(link, other) for other in protected):
                        state[index] = "g"
                    else:
                        state[index] = "G"
                        protected.append(link)
                add_stage("".join(state), duration)

    # Preserve rail, bike and pedestrian service separately using the
    # original combinations, without reintroducing permissive left turns.
    auxiliary = set()
    for phase in original:
        state = "".join(c if i not in road and i not in crossings and c in "Gg" else "r"
                        for i, c in enumerate(phase.state))
        if state != "r" * size and state not in auxiliary:
            add_stage(state, phase.duration)
            auxiliary.add(state)
    if crossings:
        # Give the last vehicles time to exit, then admit pedestrians only.
        # The bridge holds the final all-red while a crossing is occupied.
        phases[-1] = (4, "r" * size)
        phases.append((10, "".join("G" if i in crossings else "r" for i in range(size))))
        phases.append((4, "r" * size))
    return phases
