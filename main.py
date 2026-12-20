"""Fastest maze shortest-path solver (make.fun).

Reads the single .in file in MAKEFUN_INPUT_DIR (fallback /input), which
holds one or more mazes separated by exactly one empty line, and writes
one answer per maze to the matching .out file in MAKEFUN_OUTPUT_DIR
(fallback /output): the fewest 4-directional moves from S to E, or -1.

Two exact searches are picked per maze.  Open or lightly walled mazes
use A* with the Manhattan heuristic and depth-first tie-breaking, which
walks almost straight to the exit when the heuristic is informative.
Corridor mazes (perfect mazes, serpentines), dense random walls and
small mazes use a bidirectional breadth-first search over a flat,
wall-padded bytearray, expanding whichever frontier is smaller one
whole level at a time; the first level that reaches a cell already
seen from the other side proves the distance is the sum of the two
level counts, and a sealed start or exit is reported unreachable
without searching the rest of the maze.

A* is watched while it runs: if the detour it is being forced into
grows large, or it expands many cells without getting deeper, the
heuristic is misleading on this maze (a wall with one far gap, a cup
around the start), so it is abandoned and the bidirectional search
answers instead.  The solver is deterministic, with no randomness and
no wall-clock cutoffs.  The newline at the end of every row doubles as
a wall in both searches, so no move can wrap around a row or the grid
edge.
"""

import os

# Byte translation: walls and row-ending newlines become 1, open cells 0.
_WALL = bytes(1 if chr(i) in "#\n" else 0 for i in range(256))


def _bfs(chunk, stride):
    """Exact bidirectional BFS distance for one maze."""
    # State per cell: 0 unvisited, 1 wall, 2 seen from S, 3 seen from E.
    # A padding row of walls above and below removes bounds checks.
    state = bytearray(b"\x01" * stride)
    state += chunk.translate(_WALL)
    state += b"\x01" * stride
    start = chunk.find(83) + stride  # 'S'
    goal = chunk.find(69) + stride  # 'E'
    state[start] = 2
    state[goal] = 3
    front_a = [start]
    front_b = [goal]
    depth_a = 0
    depth_b = 0
    while front_a and front_b:
        if len(front_a) <= len(front_b):
            depth_a += 1
            nxt = []
            append = nxt.append
            for u in front_a:
                v = u - 1
                x = state[v]
                if x == 0:
                    state[v] = 2
                    append(v)
                elif x == 3:
                    return depth_a + depth_b
                v = u + 1
                x = state[v]
                if x == 0:
                    state[v] = 2
                    append(v)
                elif x == 3:
                    return depth_a + depth_b
                v = u - stride
                x = state[v]
                if x == 0:
                    state[v] = 2
                    append(v)
                elif x == 3:
                    return depth_a + depth_b
                v = u + stride
                x = state[v]
                if x == 0:
                    state[v] = 2
                    append(v)
                elif x == 3:
                    return depth_a + depth_b
            front_a = nxt
        else:
            depth_b += 1
            nxt = []
            append = nxt.append
            for u in front_b:
                v = u - 1
                x = state[v]
                if x == 0:
                    state[v] = 3
                    append(v)
                elif x == 2:
                    return depth_a + depth_b
                v = u + 1
                x = state[v]
                if x == 0:
                    state[v] = 3
                    append(v)
                elif x == 2:
                    return depth_a + depth_b
                v = u - stride
                x = state[v]
                if x == 0:
                    state[v] = 3
                    append(v)
                elif x == 2:
                    return depth_a + depth_b
                v = u + stride
                x = state[v]
                if x == 0:
                    state[v] = 3
                    append(v)
                elif x == 2:
                    return depth_a + depth_b
            front_b = nxt
    return -1


def _astar(chunk, stride):
    """Exact A* distance, or None if the heuristic looks misleading."""
    from heapq import heappop, heappush

    # dist per cell: 1 wall, 0 unvisited, otherwise g + 2.
    dist = [1] * stride + list(chunk.translate(_WALL)) + [1] * stride
    start = chunk.find(83) + stride
    goal = chunk.find(69) + stride
    goal_r, goal_c = divmod(goal, stride)
    start_r, start_c = divmod(start, stride)
    dist[start] = 2
    h0 = abs(start_r - goal_r) + abs(start_c - goal_c)
    # Heap entries (f, -g, cell, h): among equal f the deepest cell
    # goes first, which keeps A* from spreading over equal-cost paths.
    heap = [(h0, 0, start, h0)]
    expansions = 0
    deepest = 0
    cap = len(chunk) // 3
    while heap:
        f, neg_g, u, h = heappop(heap)
        g = -neg_g
        if u == goal:
            return g
        if dist[u] != g + 2:
            continue
        expansions += 1
        if g > deepest:
            deepest = g
        if expansions & 1023 == 0:
            # A large forced detour, or many expansions without depth,
            # means a barrier is fooling the heuristic: give up and
            # let the bidirectional search answer.
            if f - h0 > 160 or expansions > cap:
                return None
            if expansions > 6000 and expansions > 30 * (deepest + 1):
                return None
        ng = g + 1
        nd = ng + 2
        r, c = divmod(u, stride)
        v = u - 1
        x = dist[v]
        if x == 0 or (x > 1 and x > nd):
            dist[v] = nd
            hh = h - 1 if c > goal_c else h + 1
            heappush(heap, (ng + hh, -ng, v, hh))
        v = u + 1
        x = dist[v]
        if x == 0 or (x > 1 and x > nd):
            dist[v] = nd
            hh = h - 1 if c < goal_c else h + 1
            heappush(heap, (ng + hh, -ng, v, hh))
        v = u - stride
        x = dist[v]
        if x == 0 or (x > 1 and x > nd):
            dist[v] = nd
            hh = h - 1 if r > goal_r else h + 1
            heappush(heap, (ng + hh, -ng, v, hh))
        v = u + stride
        x = dist[v]
        if x == 0 or (x > 1 and x > nd):
            dist[v] = nd
            hh = h - 1 if r < goal_r else h + 1
            heappush(heap, (ng + hh, -ng, v, hh))
    return -1


def _corridor_like(chunk, stride):
    """Sampled check: looped-maze corridors vs dense random walls.

    Both sit near 35-40% walls, but random walls leave many dead-end
    cells (degree at most 1) where A* thrashes, while opened-up maze
    corridors have few dead ends and enough junctions for A* to win.
    """
    n = len(chunk)
    step = (n // 1200) | 1
    open_cells = 0
    dead_ends = 0
    junctions = 0
    for i in range(0, n, step):
        if chunk[i] in (35, 10):
            continue
        open_cells += 1
        degree = 0
        if i > 0 and chunk[i - 1] not in (35, 10):
            degree += 1
        if i + 1 < n and chunk[i + 1] not in (35, 10):
            degree += 1
        if i >= stride and chunk[i - stride] not in (35, 10):
            degree += 1
        if i + stride < n and chunk[i + stride] not in (35, 10):
            degree += 1
        if degree <= 1:
            dead_ends += 1
        elif degree >= 3:
            junctions += 1
    return (
        open_cells >= 50
        and dead_ends < 0.06 * open_cells
        and junctions > 0.25 * open_cells
    )


def solve(chunk):
    """Shortest S->E distance in one maze (bytes, rows joined by LF)."""
    width = chunk.find(10)
    if width < 0:
        width = len(chunk)
    stride = width + 1
    n = len(chunk)
    if n >= 6000:
        wall_share = chunk.count(35) / n
        if wall_share <= 0.30 or (
            wall_share <= 0.42 and _corridor_like(chunk, stride)
        ):
            answer = _astar(chunk, stride)
            if answer is not None:
                return answer
    return _bfs(chunk, stride)


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    name = None
    for entry in os.listdir(in_dir):
        if entry.endswith(".in"):
            name = entry
            break
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    answers = []
    for chunk in data.split(b"\n\n"):
        if chunk.endswith(b"\n"):
            chunk = chunk[:-1]
        if chunk:
            answers.append(str(solve(chunk)))
    os.makedirs(out_dir, exist_ok=True)
    out_name = name[:-3] + ".out"
    with open(os.path.join(out_dir, out_name), "w") as fh:
        fh.write("\n".join(answers) + "\n")


if __name__ == "__main__":
    main()
