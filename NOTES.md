# Design notes

## Deliberation (2026-12-01)
Three internal voices argued: (1) min2phase-style two-phase, (2) optimal IDA* with pattern databases,
(3) hybrid (two-phase + tightening search + local re-optimisation).
- IDA*/PDB: a Korf corner PDB is 88M entries: too big to ship in 1 MiB, 30-60 s to build in JS; cheap
  heuristics leave 10^9+ nodes at depth 17-18. Rejected as the primary solver.
- Two-phase: small runtime tables, first answer in ms, anytime improvement over 6 views. Chosen.
- Hybrid: window re-optimisation cheap but low yield; big axis-combined table not worth it.

## Decision and what was built
Two-phase, every table generated at runtime, search budgeted by node count only (1.6e8 for the set).
- 6 views (3 axes x cube/inverse), round-robin per phase-1 depth d1, shared best length B,
  phase 2 bounded by B-1-d1.
- Cross-axis bound (own addition): phase 1 also tracks the other two axes' phase-1 coordinates; any
  solution must reach every axis's G1, so it prunes on g + h_axis > B-1.
- Exact phase-1 distance near G1 (own addition, the big win): hash of cosets within 5 moves, plus a
  2-bit table (<=6 / 7 / 8 / farther) over (flip,slice) classes under the 8 UD-preserving rotations
  (127,166 classes) x twist, 70 MB, BFS-built in ~1.5 s. Replaces the loose pair heuristics in the last
  8 levels of every phase-1 iteration. Self-tested: no false negatives; 6.22% of cosets within 8.
- Pair tables (twist x slice, flip x slice, twist x flip) still prune above that zone.

## Rejected experiments
- Bloom filter for <=8 (128 MB): +9 s build, 346 MB RSS, no gain at equal wall.
- Window re-optimisation (w=11/13): zero improvements.
- Dropping the pair tables: first-solution search explodes (>10 min).
