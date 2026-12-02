# ExpNo 4 : Implement A* Search Algorithm for a Graph

### Name: Jerrin Jose J

### Register Number: 212225040152

## AIM:

To implement A* search and find a least-cost path in a weighted graph using Python 3.

## Theory

A* selects the frontier node with minimum f(n) = g(n) + h(n), where g(n) is the cost from the start and h(n) estimates the remaining cost. A priority queue stores candidates and a parent map reconstructs the path. A better g value reopens a node, allowing inconsistent admissible heuristics. With non-negative costs, an admissible heuristic and h(goal) = 0, removing the goal from the priority queue gives an optimal path. The supplied heuristic values are used unchanged; both sample path costs are verified as 10.

## DESIGN STEPS

### STEP 1:

Read weighted undirected edges and the heuristic for each vertex.

### STEP 2:

Insert the start with g = 0 and f = h(start).

### STEP 3:

Remove the frontier entry with smallest f and ignore obsolete entries.

### STEP 4:

Relax each outgoing edge; record an improved cost and parent and insert a new entry.

### STEP 5:

When the goal is removed, follow the parent links and reverse them to display the path and cost.

## Program:

```python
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
```

## Output:

### Run 1

```text
$ python astar.py < input_1.txt
```

Input:

```text
10 14
A B 6
A F 3
B D 2
B C 3
C D 1
C E 5
D E 8
E I 5
E J 5
F G 1
G I 3
I J 3
F H 7
I H 2
A 10
B 8
C 5
D 7
E 3
F 6
G 5
H 3
I 1
J 0
```

Output:

```text
Path found: ['A', 'F', 'G', 'I', 'J']
Path cost: 10
```

### Run 2

```text
$ python astar.py < input_2.txt
```

Input:

```text
6 6
A B 2
B C 1
A E 3
B G 9
E D 6
D G 1
A 11
B 6
C 99
E 7
D 1
G 0
```

Output:

```text
Path found: ['A', 'E', 'D', 'G']
Path cost: 10
```

## Result:

Thus, A* search was implemented successfully. The paths A-F-G-I-J and A-E-D-G were found for the supplied graphs, each with total cost 10.

## Reference

Lab template: https://github.com/swedha333/A-STAR.git
