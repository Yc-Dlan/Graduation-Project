"""Weighted graph search independent of the map and ROS."""

from heapq import heappop, heappush
from itertools import count
from math import inf


def dijkstra(starts, goal, neighbors):
    """Return (cost, nodes, edge values), or None when no route reaches goal.

    Starts maps initial nodes to their costs. Neighbors yields
    (target, nonnegative cost, edge value) for a node.
    """
    distances = dict(starts)
    previous = {}
    order = count()
    queue = []
    for node, cost in starts.items():
        heappush(queue, (cost, next(order), node))
    while queue:
        cost, _, node = heappop(queue)
        if cost > distances[node]:
            continue
        if node == goal:
            nodes, values = [node], []
            while node in previous:
                node, value = previous[node]
                nodes.append(node)
                values.append(value)
            return cost, nodes[::-1], values[::-1]
        for target, edge_cost, value in neighbors(node):
            new_cost = cost + edge_cost
            if new_cost < distances.get(target, inf):
                distances[target] = new_cost
                previous[target] = node, value
                heappush(queue, (new_cost, next(order), target))
    return None
