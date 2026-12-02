from collections import defaultdict
from heapq import heappop, heappush
from itertools import count
import sys

def astar(graph, heuristic, start, goal):
    order = count()
    frontier = [(heuristic[start], next(order), 0, start)]
    best_cost, parent = {start: 0}, {start: None}
    while frontier:
        _, _, cost, node = heappop(frontier)
        if cost != best_cost[node]:
            continue
        if node == goal:
            path = []
            while node is not None:
                path.append(node)
                node = parent[node]
            return path[::-1], cost
        for neighbour, weight in graph.get(node, []):
            if weight < 0:
                raise ValueError('A* requires non-negative edge costs.')
            candidate = cost + weight
            if candidate < best_cost.get(neighbour, float('inf')):
                best_cost[neighbour] = candidate
                parent[neighbour] = node
                heappush(frontier, (candidate + heuristic[neighbour],
                                    next(order), candidate, neighbour))
    return None, float('inf')

def main():
    n, m = map(int, input().split())
    graph = defaultdict(list)
    for _ in range(m):
        u, v, weight = input().split()
        weight = float(weight)
        graph[u].append((v, weight))
        graph[v].append((u, weight))
    heuristic = {}
    for _ in range(n):
        node, value = input().split()
        heuristic[node] = float(value)
    start = sys.argv[1] if len(sys.argv) > 1 else next(iter(heuristic))
    goal = sys.argv[2] if len(sys.argv) > 2 else list(heuristic)[-1]
    path, cost = astar(graph, heuristic, start, goal)
    if path is None:
        print('Path does not exist!')
    else:
        print('Path found:', path)
        print(f'Path cost: {cost:g}')

if __name__ == '__main__':
    main()
