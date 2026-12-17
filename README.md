# Fastest Python Maze Shortest-Path Solver

[![make.fun bounty](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/eint89/maze-shortest-path-fast/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/eint89/maze-shortest-path-fast/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Entry for the [make.fun bounty](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447):
given grid mazes (`#` wall, `.` open, `S` start, `E` exit), write the
fewest 4-directional moves from `S` to `E` per maze, or `-1` when
unreachable. Among entries passing every hidden test, least total
CPU time wins.

## How it works

`main.py` (Python 3.13, standard library only) reads the single file
in the input directory and writes one answer line per maze. Each
maze is solved by one of two exact breadth-first engines, chosen
per maze:

- **Bit-parallel BFS** for mostly-open mazes whose Manhattan lower
  bound is short relative to the grid area: the whole grid is one
  big integer, one bit per cell, with newline cells as wall bits so
  rows can never wrap. Each BFS level is a few C-speed shifts and
  ors on that integer.
- **Per-cell BFS** over a flat list of byte values for corridor and
  perfect mazes, where the path runs to thousands of levels but
  each level holds few cells. Neighbour indices are `p-1`, `p+1`,
  `p-stride`, `p+stride`; the newline at each row end and a padded
  wall row above and below make wrap-around impossible.

A bounded bidirectional probe runs first and settles small mazes
and enclosed-pocket cases exactly; the bit-parallel engine is
abandoned for the per-cell engine if it exceeds a level cap, so a
twisty maze wastes only a bounded slice of work.

## License

MIT — see [LICENSE](LICENSE).
