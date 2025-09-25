import argparse, time, random, os
from src.grid import Grid, MovingObstacle
from src import planners, local_search
def parse_schedule_from_map(path):
    with open(path,'r',encoding='utf-8') as f:
        text = f.read()
    if '===SCHEDULE===' not in text:
        return {}
    sched_txt = text.split('===SCHEDULE===',1)[1].strip()
    lines = [ln.strip() for ln in sched_txt.splitlines() if ln.strip() and not ln.strip().startswith('#')]
    sched = {}
    for ln in lines:
        parts = [p.strip() for p in ln.split(',')]
        if len(parts)>=3 and parts[0].isdigit():
            t,x,y = int(parts[0]), int(parts[1]), int(parts[2])
            sched[t] = (x,y)
    return sched
def run_sim(mapfile, planner_name='a_star', seed=0, compare=False, out_log=None):
    random.seed(seed)
    grid, start, goal = Grid.load_from_file(mapfile)
    schedule = parse_schedule_from_map(mapfile)
    moving = []
    if schedule:
        moving.append(MovingObstacle(schedule))
    planner = getattr(planners, planner_name) if hasattr(planners, planner_name) else planners.a_star
    print(f"Loaded map: {mapfile} start={start} goal={goal} moving_obstacles={bool(moving)}")
    res = planner(grid, start, goal)
    print(f"Initial plan: cost={res.cost:.2f} nodes={res.nodes_expanded} time={res.time_taken:.3f}s len={len(res.path)}")
    log = []
    t = 0
    path = res.path
    i = 0
    replans = 0
    while i < len(path)-1 and t < 1000:
        next_cell = path[i+1]
        blocked = False
        for mo in moving:
            pos = mo.position_at(t+1)
            if pos == next_cell:
                blocked = True
                break
        if blocked:
            replans += 1
            log.append(f"Time {t+1}: next cell {next_cell} blocked by moving obstacle -> attempt local repair")
            repaired, rcost, rtime = local_search.hill_climb_repair(grid, path[i:], moving)
            if repaired and repaired[0] == path[i]:
                path = path[:i+1] + repaired[1:]
                log.append(f"Local repair succeeded: new segment len {len(repaired)} cost {rcost:.2f}")
            else:
                log.append(f"Local repair failed -> full replan with A*")
                res2 = planners.a_star(grid, path[i], goal)
                path = path[:i+1] + res2.path[1:]
                log.append(f"Replan cost={res2.cost:.2f} nodes={res2.nodes_expanded} time={res2.time_taken:.3f}s len={len(res2.path)}")
        else:
            i += 1
            t += 1
        if t > 10000:
            break
    final_cost = sum(grid.terrain_cost(p) for p in path[1:])
    print(f"Finished. replans={replans} final_cost={final_cost:.2f} steps_taken={t}")
    if out_log:
        with open(out_log,'w',encoding='utf-8') as f:
            f.write('\\n'.join(log))
    else:
        for ln in log:
            print(ln)
if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--map', required=True)
    parser.add_argument('--planner', default='a_star', choices=['a_star','uniform_cost_search','bfs'])
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--compare', action='store_true')
    parser.add_argument('--out', type=str, default=None)
    args = parser.parse_args()
    run_sim(args.map, planner_name=args.planner, seed=args.seed, compare=args.compare, out_log=args.out)
