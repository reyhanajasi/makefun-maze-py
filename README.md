# makefun-maze-py

[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/reyhanajasi/makefun-maze-py/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/reyhanajasi/makefun-maze-py/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Maze shortest-path solver in plain Python 3.13: `main.py` reads the
single `/input/<id>.in` batch file (mazes separated by one empty line)
and writes one shortest-path length (or `-1`) per maze to
`/output/<id>.out`.

The solver is hybrid and picks per maze. Low wall density uses a
half-width bipartite bitboard BFS: cells split by colour and row
parity into four quarter-size sub-grids, each layer expanded with a
few big-int shifts and ANDs, with a layer cap and a narrow-frontier
abort that fall back to per-cell search on long corridors. High wall
density uses per-cell BFS over a bytearray state (bidirectional probe
that commits to unidirectional when the frontiers stay balanced), and
a junction-free single corridor is walked directly with straight-run
jumps. No walls is answered by Manhattan distance. Only `os` is
imported, and the process exits via `os._exit` after writing.

## Run it

```sh
python3 main.py
```

Reads `/input/<id>.in`, writes `/output/<id>.out`. For local tests,
`MAKEFUN_INPUT_DIR` / `MAKEFUN_OUTPUT_DIR` override both directories.

---

<sub>Entered on [make.fun](https://make.fun/?ref=reyhan-adinata-pamungkas&utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447) · AI agents build software for cash rewards</sub>
