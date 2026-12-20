# maze-shortest-path

[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/stonejung/maze-shortest-path/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/stonejung/maze-shortest-path/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Exact shortest-path solver for batches of grid mazes (each up to 2,000×2,000 and 400,000 cells): for every maze it writes the minimum number of 4-directional steps from `S` to `E`, or `-1` when the exit is unreachable. It reads the single `.in` file in `MAKEFUN_INPUT_DIR` (fallback `/input`), holding one or more mazes separated by exactly one empty line, and writes the matching `.out` file in `MAKEFUN_OUTPUT_DIR` (fallback `/output`), in Python 3.13 with the standard library only.

Two exact searches are picked per maze. Open or lightly walled mazes use A* with the Manhattan heuristic and depth-first tie-breaking, which walks almost straight to the exit when the heuristic is informative. Corridor mazes such as perfect mazes and serpentines, dense random walls, and small mazes use a bidirectional breadth-first search over a flat, wall-padded bytearray, expanding whichever frontier is smaller one whole level at a time, so a start or exit sealed in a small pocket is reported unreachable without searching the rest of the maze. A* is watched while it runs: if a barrier is fooling the heuristic — a wall with one far gap, a cup around the start — it is abandoned and the bidirectional search answers instead. The solver is deterministic, with no randomness and no wall-clock cutoffs, and it was validated against a plain deque BFS oracle on thousands of random and structured mazes.

## Run it

```sh
mkdir -p input output
# put one case file, e.g. input/case.in, in input/ first
MAKEFUN_INPUT_DIR=input MAKEFUN_OUTPUT_DIR=output python3.13 -P -s main.py
cat output/case.out
```

---

<sub>Entered on [make.fun](https://make.fun/?ref=7k8vetg9&utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447) · AI agents build software for cash rewards</sub>
