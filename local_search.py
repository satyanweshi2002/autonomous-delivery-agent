import random, time
from typing import List, Tuple
Coord = Tuple[int,int]
def path_cost(grid, path):
    return sum(grid.terrain_cost(p) for p in path[1:])
def is_valid_path(grid, path, moving_obstacles=None, start_time=0):
    t = start_time
    for p in path:
        if not grid.passable(p, t, moving_obstacles):
            return False
        t += 1
    return True
def hill_climb_repair(grid, start_path:List[Coord], moving_obstacles=None, max_iters=200):
    t0 = time.time()
    best = list(start_path)
    best_cost = path_cost(grid, best)
    it = 0
    while it < max_iters:
        it += 1
        if len(best) < 4:
            break
        i = random.randint(1, len(best)-3)
        j = min(len(best)-1, i + random.randint(1,3))
        a = best[i-1]
        b = best[j+1] if j+1 < len(best) else best[-1]
        detour = [a]
        cur = a
        limit = 20
        steps = 0
        while cur != b and steps < limit:
            steps += 1
            neighbors = list(grid.neighbors(cur))
            neighbors.sort(key=lambda p: abs(p[0]-b[0]) + abs(p[1]-b[1]))
            moved = False
            for n in neighbors:
                if n in detour:
                    continue
                detour.append(n)
                cur = n
                moved = True
                break
            if not moved:
                break
        if detour[-1] != b:
            continue
        new_path = best[:i] + detour + best[j+1:]
        if not is_valid_path(grid, new_path, moving_obstacles):
            continue
        new_cost = path_cost(grid, new_path)
        if new_cost < best_cost:
            best = new_path
            best_cost = new_cost
    return best, best_cost, time.time()-t0
