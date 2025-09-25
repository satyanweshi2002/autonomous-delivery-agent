import time
from typing import List, Tuple, Dict, Optional
Coord = Tuple[int,int]
class MovingObstacle:
    def __init__(self, schedule: Dict[int, Coord]):
        self.schedule = schedule
    def position_at(self, t:int) -> Optional[Coord]:
        return self.schedule.get(t, None)
class Grid:
    def __init__(self, width:int, height:int, cells:List[List[str]]):
        self.width = width
        self.height = height
        self.cells = cells
    @staticmethod
    def load_from_file(path:str):
        with open(path,'r',encoding='utf-8') as f:
            lines = [ln.rstrip('\\n') for ln in f if ln.strip() and not ln.lstrip().startswith('#')]
        first = lines[0].split()
        if len(first) >= 2 and first[0].isdigit() and first[1].isdigit():
            h = int(first[0]); w = int(first[1])
            raw = lines[1:1+h]
        else:
            raw = lines
            h = len(raw)
            w = len(raw[0])
        cells = [list(row) for row in raw]
        start = goal = None
        for y,row in enumerate(cells):
            for x,ch in enumerate(row):
                if ch=='S':
                    start = (x,y)
                if ch=='G':
                    goal = (x,y)
        return Grid(w,h,cells), start, goal
    def in_bounds(self, coord:Coord):
        x,y = coord
        return 0 <= x < self.width and 0 <= y < self.height
    def passable(self, coord:Coord, t:int=0, moving_obstacles:List[MovingObstacle]=None):
        x,y = coord
        ch = self.cells[y][x]
        if ch == '#':
            return False
        if moving_obstacles:
            for mo in moving_obstacles:
                pos = mo.position_at(t)
                if pos == (x,y):
                    return False
        return True
    def terrain_cost(self, coord:Coord):
        x,y = coord
        ch = self.cells[y][x]
        if ch == '#' : return float('inf')
        if ch in ('S','G','.','M'):
            return 1
        if ch.isdigit():
            return int(ch)
        return 1
    def neighbors(self, coord:Coord):
        x,y = coord
        for dx,dy in [(1,0),(-1,0),(0,1),(0,-1)]:
            nx,ny = x+dx, y+dy
            if 0<=nx<self.width and 0<=ny<self.height:
                yield (nx,ny)
