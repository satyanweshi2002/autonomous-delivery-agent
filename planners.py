import time, heapq
from typing import Tuple, Dict, List
from src.grid import Coord
class PlannerResult:
    def __init__(self, path, cost, nodes_expanded, time_taken):
        self.path = path
        self.cost = cost
        self.nodes_expanded = nodes_expanded
        self.time_taken = time_taken
def reconstruct(came_from, end):
    path = []
    cur = end
    while cur in came_from:
        path.append(cur)
        cur = came_from[cur]
    path.append(cur)
    path.reverse()
    return path
def uniform_cost_search(grid, start:Coord, goal:Coord, moving_obstacles=None):
    t0 = time.time()
    frontier = []
    heapq.heappush(frontier, (0, start))
    came_from = {}
    cost_so_far = {start:0}
    nodes = 0
    while frontier:
        c, current = heapq.heappop(frontier)
        nodes += 1
        if current == goal:
            path = reconstruct(came_from, current)
            return PlannerResult(path, cost_so_far[current], nodes, time.time()-t0)
        for nxt in grid.neighbors(current):
            new_cost = cost_so_far[current] + grid.terrain_cost(nxt)
            if nxt not in cost_so_far or new_cost < cost_so_far[nxt]:
                cost_so_far[nxt] = new_cost
                heapq.heappush(frontier, (new_cost, nxt))
                came_from[nxt] = current
    return PlannerResult([], float('inf'), nodes, time.time()-t0)
def manhattan(a,b):
    return abs(a[0]-b[0]) + abs(a[1]-b[1])
def a_star(grid, start:Coord, goal:Coord, moving_obstacles=None):
    t0 = time.time()
    min_cost = 1
    frontier = []
    heapq.heappush(frontier, (0 + manhattan(start,goal)*min_cost, 0, start))
    came_from = {}
    cost_so_far = {start:0}
    nodes = 0
    while frontier:
        f, g, current = heapq.heappop(frontier)
        nodes += 1
        if current == goal:
            path = reconstruct(came_from, current)
            return PlannerResult(path, cost_so_far[current], nodes, time.time()-t0)
        for nxt in grid.neighbors(current):
            new_cost = cost_so_far[current] + grid.terrain_cost(nxt)
            if nxt not in cost_so_far or new_cost < cost_so_far[nxt]:
                cost_so_far[nxt] = new_cost
                priority = new_cost + manhattan(nxt,goal)*min_cost
                heapq.heappush(frontier, (priority, new_cost, nxt))
                came_from[nxt] = current
    return PlannerResult([], float('inf'), nodes, time.time()-t0)
def bfs(grid, start:Coord, goal:Coord):
    from collections import deque
    t0 = time.time()
    frontier = deque([start])
    came_from = {}
    visited = {start}
    nodes = 0
    while frontier:
        current = frontier.popleft()
        nodes += 1
        if current == goal:
            path = reconstruct(came_from, current)
            cost = sum(grid.terrain_cost(p) for p in path[1:])
            return PlannerResult(path, cost, nodes, time.time()-t0)
        for nxt in grid.neighbors(current):
            if nxt not in visited and grid.terrain_cost(nxt) < float('inf'):
                visited.add(nxt)
                came_from[nxt] = current
                frontier.append(nxt)
    return PlannerResult([], float('inf'), nodes, time.time()-t0)
