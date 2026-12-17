# Solver design

The entry reads every maze in the input file and writes one shortest-path
length per maze, or -1 when the exit is unreachable.

Approach, in order:

1. Probe with a bidirectional breadth-first search on a flat byte grid.
   Newlines stay in the grid and act as walls, so neighbour offsets never
   wrap to the previous or next row. The smaller frontier expands first,
   which keeps corridor mazes cheap: both ends meet after exploring only
   a slice of the reachable cells.
2. When both frontiers grow large during the probe (an open maze, where
   plain BFS would flood most of the grid), switch to a bucket A* search
   guided by Manhattan distance. Edge costs are uniform, so the f-value
   of a neighbour is only ever f or f + 2; two stacks replace a heap, and
   last-in-first-out order breaks ties toward deeper nodes.
3. The A* phase has an expansion cap. If the cap is hit, the search
   resumes the bidirectional BFS probe state exactly where it left off,
   so worst-case behaviour stays bounded by ordinary BFS.

Input handling: mazes in one file are separated by a blank line, and
answers are written in the same order, one integer per line. The program
reads from the make.fun input directory and writes to the output
directory, falling back to /input and /output.

## Verification

- All three kit examples (ex1-brief, ex2-edges, p1-practice) reproduce
  the reference output exactly.
- 293 generated mazes (1xN, Nx1, 2x2, wall densities from 0% to 70%,
  random start/exit, unreachable exits) match a slow reference BFS.
- Local timing, process start included, on a throttled CPU: an open
  566x566 maze takes about 38 ms, a 30%-wall 566x566 maze about 48 ms,
  a serpentine maze with an 80,230-step path about 129 ms, and a
  wall-separated no-path 566x566 maze about 143 ms — each far under the
  1.9 second per-test limit.
