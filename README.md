# Rubik's Cube Solver — make.fun

[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/Iruwae/rubiks-cube-solver-01-20261129-entry/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/Iruwae/rubiks-cube-solver-01-20261129-entry/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)

A from-scratch Kociemba two-phase solver for the 3x3x3 cube, written for the
[make.fun bounty "Build the best Rubik's Cube solver"](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129).

## How it works

- **Cubie model**: corner/edge permutation + orientation, with move tables
  derived from the six quarter turns.
- **Phase 1** reaches the subgroup G1 (corners oriented, edges oriented,
  UD-slice edges in the slice) over the twist / flip / slice-combination
  coordinates, pruned by breadth-first tables — including combined
  (flip, slice) and (twist, slice) tables built at startup.
- **Phase 2** finishes inside G1 over corner permutation, UD-edge
  permutation and slice permutation, pruned by combined (corner, slice) and
  (edge, slice) tables. Both phases are IDA* iterative deepening.
- **48 symmetry views**: every cube is solved from all 24 rotations (and the
  inverse state); the shortest solution wins. Rotations are generated at
  runtime from a small 3D facelet model.
- **Deterministic**: all search is budgeted by fixed node counts, never by
  the wall clock, so two runs produce byte-identical output. Solutions are
  post-processed (same-face merges, opposite-face commute cancellation) and
  verified against the cube before being written.

## Practice-set result

Practice score **684,744** (per-instance lengths 16/20/20/20/18/20/20/20/20/17,
avg 19.1 moves), all 10 instances answered, deterministic across two runs.
Runtime ~27 s for the whole set on one CPU (limit 60 s).

## Run

```sh
node main.ts            # reads /input/<id>/cube.txt, writes /output/<id>/solution.txt
```

`MAKEFUN_INPUT_DIR` / `MAKEFUN_OUTPUT_DIR` override the paths for local runs.
Node 22+, no dependencies, no network.
