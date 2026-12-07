# Rubik's Cube Solver — 6 December 2026

[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/E29A/rubiks-solver-20261206-v1/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/E29A/rubiks-solver-20261206-v1/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

A two-phase solver written from the cubie model up. Corner and edge
positions carry 3D coordinates, face turns are layer rotations, and
the move tables are derived from that geometry at startup. Phase 1
(twist, flip, UD-slice occupancy) is enumerated by iterative
deepening against breadth-first pruning tables; the most promising
phase-1 leaves, ranked by length plus phase-2 heuristic, each get an
optimal A* phase 2 over the permutation coordinates. Work is bounded
by a fixed node budget, never the clock, so both grader executions
answer byte for byte the same.

Run `node main.ts` with the set under `/input` (or
`MAKEFUN_INPUT_DIR` / `MAKEFUN_OUTPUT_DIR` for a local set); it writes
`/output/<id>/solution.txt` for every instance. On the kit practice
set it scores 658,050 in about 9 seconds, against the house
baseline's 585,405.
