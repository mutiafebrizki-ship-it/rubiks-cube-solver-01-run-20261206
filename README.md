# Rubik's Cube Solver

[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/mutiafebrizki-ship-it/rubiks-cube-solver-01-run-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/mutiafebrizki-ship-it/rubiks-cube-solver-01-run-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

Built for the [rubiks-cube-solver-01-run-20261206 bounty on make.fun](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206).

A from-scratch implementation of Kociemba's two-phase algorithm in a single
`main.ts` (Node 22, no dependencies).

How it works:

- A cubie model (corner/edge permutation + orientation) parses each
  54-letter facelet string; the six face turns are derived at startup
  from 3D facelet geometry, so the program carries no copied tables.
- Coordinates (twist, flip, slice, URFtoDLF, URtoDF, URtoUL, UBtoDF) with
  move tables and pruning tables generated at runtime by breadth-first
  search — no lookup data is shipped. Phase 1 is pruned by the slice/flip,
  slice/twist and combined twist/flip tables; phase 2 by two parity-aware
  slice tables.
- An IDA* search: phase 1 reaches the subgroup `<U, D, R2, F2, L2, B2>`,
  phase 2 finishes inside it. The search deepens on total solution length
  and keeps the shortest solution found.
- Each cube is also tried from the R/L and F/B axes: the facelet string is
  rotated about the URF-DBL body diagonal and its letters renamed by the
  same rotation, so the centres match again and the search runs against a
  different axis. The best solution over the three axes wins.
- The search is budgeted by a fixed NODE count (200M nodes for the whole
  set of 10 cubes, unused nodes rolling over to later cubes), never by the
  wall clock, so two runs produce byte-identical output.

Run locally:

```sh
mkdir -p out
MAKEFUN_INPUT_DIR=<kit>/practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

SPDX-License-Identifier: MIT

---

Built on [make.fun](https://make.fun/?ref=yngr0441)
