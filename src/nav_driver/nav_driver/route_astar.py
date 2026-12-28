"""A* search for directed, nonnegative weighted graphs."""

from heapq import heappop, heappush
from itertools import count
from math import inf


def astar(starts, goal, neighbors, heuristic):
    """Return (cost, nodes, edge values), or None if the goal is unreachable.

    Starts maps nodes to their initial costs. Neighbors yields (target, cost,
    edge value). Heuristic must lower-bound the remaining cost and be zero at
    the goal. Better paths can reopen nodes after they have been expanded.
    """
    costs = dict(starts)
    previous = {}
    order = count()
    queue = []
    for node, cost in costs.items():
        heappush(queue, (cost + heuristic(node), next(order), cost, node))
    while queue:
        _, _, cost, node = heappop(queue)
        if cost > costs[node]:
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
            if new_cost < costs.get(target, inf):
                costs[target] = new_cost
                previous[target] = node, value
                heappush(queue, (new_cost + heuristic(target), next(order), new_cost, target))
    return None
