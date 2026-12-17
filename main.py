"""Fastest maze shortest-path solver.

Strategy, per maze:
  1. Bidirectional BFS on a flat bytearray grid (the newline at each row
     end is a wall cell, so left/right moves never wrap), always expanding
     the smaller frontier.  This is near-optimal for corridor / perfect /
     no-path mazes, where frontiers stay tiny.
  2. After a short probe, if both frontiers are large the maze is open
     enough that a heuristic search wins by a lot, so switch to A* with a
     Manhattan heuristic.  Edge costs are 1 and the heuristic is
     consistent, so a neighbour's f is either f or f+2: two stacks act as
     the priority queue (Dial's algorithm), LIFO inside a bucket so ties
     go to the deepest node.  No heap, no tuple entries.
  3. A* runs under an expansion cap.  If it exceeds the cap (wall with a
     far gap, dense random walls, a large no-path component) the probe's
     bidirectional BFS state is resumed untouched and finishes the maze.
"""

import os

# '#' and '\n' become wall (0); '.', 'S', 'E' become open (1).
_TRANS = bytes(0 if i in (35, 10) else 1 for i in range(256))


def _astar(chunk, width, start, goal, er, ec, cap):
    """Bucket A*; return the distance, -1 for no path, None if capped."""
    grid = bytearray(chunk.translate(_TRANS))
    grid += b"\0" * width
    dist = [-1] * len(grid)
    dist[start] = 0
    grid[start] = 2
    cur = [start << 20]
    nxt = []
    expansions = 0
    while cur or nxt:
        if not cur:
            cur, nxt = nxt, []
        entry = cur.pop()
        pos = entry >> 20
        d = entry & 1048575
        if d != dist[pos]:
            continue
        if pos == goal:
            return d
        expansions += 1
        if expansions > cap:
            return None
        nd = d + 1
        row, col = divmod(pos, width)
        q = pos + 1
        v = grid[q]
        if v == 1:
            grid[q] = 2
            dist[q] = nd
            (cur if col < ec else nxt).append((q << 20) | nd)
        elif v == 2 and nd < dist[q]:
            dist[q] = nd
            (cur if col < ec else nxt).append((q << 20) | nd)
        q = pos - 1
        v = grid[q]
        if v == 1:
            grid[q] = 2
            dist[q] = nd
            (cur if col > ec else nxt).append((q << 20) | nd)
        elif v == 2 and nd < dist[q]:
            dist[q] = nd
            (cur if col > ec else nxt).append((q << 20) | nd)
        q = pos + width
        v = grid[q]
        if v == 1:
            grid[q] = 2
            dist[q] = nd
            (cur if row < er else nxt).append((q << 20) | nd)
        elif v == 2 and nd < dist[q]:
            dist[q] = nd
            (cur if row < er else nxt).append((q << 20) | nd)
        q = pos - width
        v = grid[q]
        if v == 1:
            grid[q] = 2
            dist[q] = nd
            (cur if row > er else nxt).append((q << 20) | nd)
        elif v == 2 and nd < dist[q]:
            dist[q] = nd
            (cur if row > er else nxt).append((q << 20) | nd)
    return -1


def solve(chunk):
    """Shortest S->E distance in one maze (bytes, rows joined by LF)."""
    nl = chunk.find(b"\n")
    cols = nl if nl >= 0 else len(chunk)
    width = cols + 1
    start = chunk.find(b"S")
    goal = chunk.find(b"E")
    sr, sc = divmod(start, width)
    er, ec = divmod(goal, width)
    if abs(sr - er) + abs(sc - ec) == 1:
        return 1

    grid = bytearray(chunk.translate(_TRANS))
    grid += b"\0" * width
    dist = [0] * len(grid)
    grid[start] = 2
    grid[goal] = 3
    fa = [start]
    fb = [goal]
    da = db = 0
    visited = 2
    cells = len(chunk)
    probe = min(8000, max(1200, cells // 16))
    decided = cells <= probe

    while fa and fb:
        if not decided and visited >= probe:
            decided = True
            # Large frontiers on both sides: open maze, A* territory.
            if min(len(fa), len(fb)) * 20 >= int(visited ** 0.5) * 9:
                cap = max(6000, cells // 6)
                answer = _astar(chunk, width, start, goal, er, ec, cap)
                if answer is not None:
                    return answer
                # Capped: fall through and resume this BFS as-is.
        if len(fa) <= len(fb):
            da += 1
            nf = []
            append = nf.append
            for pos in fa:
                q = pos + 1
                v = grid[q]
                if v == 1:
                    grid[q] = 2
                    dist[q] = da
                    append(q)
                elif v == 3:
                    return da + dist[q]
                q = pos - 1
                v = grid[q]
                if v == 1:
                    grid[q] = 2
                    dist[q] = da
                    append(q)
                elif v == 3:
                    return da + dist[q]
                q = pos + width
                v = grid[q]
                if v == 1:
                    grid[q] = 2
                    dist[q] = da
                    append(q)
                elif v == 3:
                    return da + dist[q]
                q = pos - width
                v = grid[q]
                if v == 1:
                    grid[q] = 2
                    dist[q] = da
                    append(q)
                elif v == 3:
                    return da + dist[q]
            visited += len(nf)
            fa = nf
        else:
            db += 1
            nf = []
            append = nf.append
            for pos in fb:
                q = pos + 1
                v = grid[q]
                if v == 1:
                    grid[q] = 3
                    dist[q] = db
                    append(q)
                elif v == 2:
                    return db + dist[q]
                q = pos - 1
                v = grid[q]
                if v == 1:
                    grid[q] = 3
                    dist[q] = db
                    append(q)
                elif v == 2:
                    return db + dist[q]
                q = pos + width
                v = grid[q]
                if v == 1:
                    grid[q] = 3
                    dist[q] = db
                    append(q)
                elif v == 2:
                    return db + dist[q]
                q = pos - width
                v = grid[q]
                if v == 1:
                    grid[q] = 3
                    dist[q] = db
                    append(q)
                elif v == 2:
                    return db + dist[q]
            visited += len(nf)
            fb = nf
    return -1


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    name = [n for n in os.listdir(in_dir) if n.endswith(".in")][0]
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    answers = [str(solve(chunk)) for chunk in data.strip(b"\n").split(b"\n\n")]
    with open(os.path.join(out_dir, name[:-3] + ".out"), "w") as fh:
        fh.write("\n".join(answers) + "\n")


main()
