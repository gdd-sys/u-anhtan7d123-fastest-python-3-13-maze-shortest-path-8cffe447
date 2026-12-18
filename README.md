# Fastest Python 3.13 Maze Shortest-Path Solver

[![make.fun](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/gdd-sys/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/gdd-sys/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Bounty: https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447

`main.py` reads every maze from the single file in `/input`, writes one
answer per maze (fewest moves S→E, or -1) to the matching file in
`/output`. Standard library only; run as `python3 -P -s main.py`.
With no `/input` it falls back to stdin/stdout for local testing.

## Why it is fast

No single search wins every maze shape, so the solver adapts — every
branch is exact:

- **Flat byte grid.** One `bytearray`, 0 = open, 1 = wall/visited.
  Newlines translate to walls (left/right can never wrap a row) and a
  padded wall row at both ends guards up/down, so neighbours are
  `p-1, p+1, p-stride, p+stride` with zero bounds checks.
- **Small mazes:** level-by-level BFS over frontier lists; the goal
  test is a C-speed `e in frontier` scan once per level.
- **Large mazes, first a probe:** BFS from E capped at 1,500 cells.
  An enclosed exit or tiny component settles no-path mazes instantly
  instead of exploring the whole start component.
- **Bucket A\* (Dial's algorithm).** With a Manhattan heuristic,
  `f = g + h` changes by 0 or +2 per move, so two bucket lists
  replace a heap. LIFO inside a bucket prefers larger `g`, walking
  almost straight across open / sparse / pillar / looped mazes.
  Entries pack position and `g` into a single int.
- **Abort when the heuristic lies.** If the detour `f - h0` or the
  expansion count grows too large (perfect and serpentine mazes),
  A\* stops and bidirectional BFS takes over: smaller frontier first
  (small components finish no-path mazes immediately), meeting test
  via a C-speed `any(map(grid.__getitem__, frontier))` scan. If both
  frontiers stay tiny for hundreds of levels it is a corridor maze,
  so it continues as plain BFS from the forward frontier — the
  visited ball is reused, nothing is repeated.
- **Dense mazes** (>52% walls) go straight to bidirectional BFS.

## Verification

- All 3 public examples byte-identical to the reference outputs
  (brief, edges, practice).
- 605 random/structured mazes (1×N, N×1, densities 0–70%, perfect,
  serpentine, open, pillars; up to ~75k cells) checked against an
  independent reference BFS — all match, plus hand-built edge cases
  (adjacent S/E, walled-off E, 2,000-cell single row/column).

## Benchmarks

Local CPython 3.12 on a shared CPU (best of 3; absolute numbers are
noisy, ratios are the point). Baseline = reference-style BFS
(`collections.deque` + distance list, row/column bounds checks).
Each synthetic maze is ~300k cells, the hidden-test scale.

| Maze | Answer | This solver | Naive BFS | Speedup |
|---|---:|---:|---:|---:|
| Open 600×500 | 1098 | 1.5 ms | 695 ms | 458× |
| Random walls 12% | 1098 | 10.8 ms | 621 ms | 58× |
| Random walls 25% | 1098 | 7.0 ms | 525 ms | 75× |
| Random walls 35% (no path) | -1 | 2.0 ms | 489 ms | 250× |
| Perfect maze 601×501 | 38956 | 43.6 ms | 316 ms | 7.3× |
| Serpentine 600×500 | 74950 | ~75 ms | 536 ms | ~7× |
| Pillar lattice 600×500 | 1098 | 2.7 ms | 516 ms | 188× |
| **Suite total** | | **~180 ms** | **3,699 ms** | **~20×** |
| Public practice file (6 mazes) | | 25 ms | 342 ms | 13× |

The corridor cases (perfect/serpentine) are the floor: every open
cell must be visited, and there the solver is a tight frontier BFS
with no per-cell bounds checks, tuple coordinates, or distance list.
