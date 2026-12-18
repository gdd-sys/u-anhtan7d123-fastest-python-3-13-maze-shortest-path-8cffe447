#!/usr/bin/env python3
"""Fastest maze shortest-path solver (make.fun bounty).

Reads every maze from the single file in /input and writes one answer
per maze to the matching file in /output.  Falls back to stdin/stdout
when /input is absent (local testing only).

Algorithm (adaptive, all exact):
  * The grid is one flat bytearray, 0 = open, 1 = wall/visited.
    Newlines become walls, so left/right moves can never wrap a row;
    a padded wall row at both ends makes up/down moves safe too.
    Neighbours are p-1, p+1, p-stride, p+stride with no bounds checks.
  * Small mazes: level-by-level BFS with frontier lists.
  * Large mazes: first probe E's connected component (capped); a
    tiny/exhausted component settles enclosed/no-path mazes at once.
    Then bucket A* (Dial's algorithm): f = g + Manhattan changes by
    0 or +2 per move, so two bucket lists replace a heap; LIFO inside
    a bucket prefers larger g (depth-first toward the goal), which
    walks almost straight across open grids.  Entries pack pos and g
    into one int.  If the detour (f - h0) or the expansion count
    grows too large the heuristic is misleading (perfect/serpentine
    mazes), so the search aborts to bidirectional BFS.
  * Bidirectional BFS expands the smaller frontier (a small component
    on either side finishes no-path mazes immediately) and checks
    for a meeting with a C-speed scan of the new frontier.  If both
    frontiers stay tiny for hundreds of levels it is a corridor maze,
    where plain BFS is cheaper per cell, so it continues as plain BFS
    from the forward frontier with no work repeated.
"""
import os

# '#' and '\n' -> 1 (wall); '.', 'S', 'E' -> 0 (open)
_TABLE = bytes.maketrans(b"#\n.SE", b"\x01\x01\x00\x00\x00")


def _grid(b):
    """Return (bytearray grid, stride, start, exit) for one maze."""
    c = b.find(10)
    if c < 0:
        c = len(b)
    stride = c + 1
    pad = b"\x01" * stride
    g = bytearray(pad + b.translate(_TABLE) + pad)
    return g, stride, b.find(83) + stride, b.find(69) + stride


def _plain(g, stride, s, e):
    """Level BFS from s; g is mutated (visited = 1)."""
    g[s] = 1
    frontier = [s]
    d = 0
    st = stride
    while frontier:
        d += 1
        nxt = []
        app = nxt.append
        for p in frontier:
            n = p - 1
            if not g[n]:
                g[n] = 1
                app(n)
            n = p + 1
            if not g[n]:
                g[n] = 1
                app(n)
            n = p - st
            if not g[n]:
                g[n] = 1
                app(n)
            n = p + st
            if not g[n]:
                g[n] = 1
                app(n)
        if e in nxt:
            return d
        frontier = nxt
    return -1


def _probe(g, stride, s, e, cap=1500):
    """BFS from e, capped.  Returns the answer if settled, else None."""
    g[e] = 1
    frontier = [e]
    d = 0
    seen = 1
    st = stride
    while frontier:
        d += 1
        nxt = []
        app = nxt.append
        for p in frontier:
            n = p - 1
            if not g[n]:
                g[n] = 1
                app(n)
            n = p + 1
            if not g[n]:
                g[n] = 1
                app(n)
            n = p - st
            if not g[n]:
                g[n] = 1
                app(n)
            n = p + st
            if not g[n]:
                g[n] = 1
                app(n)
        if s in nxt:
            return d
        seen += len(nxt)
        if seen > cap:
            return None
        frontier = nxt
    return -1


def _bucket(g, stride, s, e):
    """Bucket A*.  Returns the answer, or None to abort to bidir BFS."""
    st = stride
    er, ec = divmod(e, st)
    sr, sc = divmod(s, st)
    buckets = [[s], []]
    cur = 0
    exp = 0
    while cur < len(buckets):
        bl = buckets[cur]
        if not bl:
            cur += 1
            continue
        if cur > 28 and exp > 1500:
            return None
        if cur + 1 >= len(buckets):
            buckets.append([])
        nxt = buckets[cur + 1]
        while bl:
            entry = bl.pop()
            p = entry & 524287
            if g[p]:
                continue
            gv = entry >> 19
            if p == e:
                return gv
            g[p] = 1
            exp += 1
            if exp > 80000:
                return None
            enc = (gv + 1) << 19
            r, c = divmod(p, st)
            n = p - 1
            if not g[n]:
                (bl if c > ec else nxt).append(n | enc)
            n = p + 1
            if not g[n]:
                (bl if c < ec else nxt).append(n | enc)
            n = p - st
            if not g[n]:
                (bl if r > er else nxt).append(n | enc)
            n = p + st
            if not g[n]:
                (bl if r < er else nxt).append(n | enc)
        cur += 1
    return -1


def _bidir(b):
    """Bidirectional BFS, smaller frontier first, corridor switch."""
    ga, st, s, e = _grid(b)
    gb = bytearray(ga)
    ga[s] = 1
    gb[e] = 1
    ff = [s]
    fb = [e]
    df = db = 0
    while True:
        if df + db >= 400 and len(ff) < 16 and len(fb) < 16:
            # Corridor maze: plain BFS from the forward frontier is
            # cheaper per cell; ga already holds the forward visited
            # ball of radius df, so nothing is repeated.
            frontier = ff
            d = df
            g = ga
            while frontier:
                d += 1
                nxt = []
                app = nxt.append
                for p in frontier:
                    n = p - 1
                    if not g[n]:
                        g[n] = 1
                        app(n)
                    n = p + 1
                    if not g[n]:
                        g[n] = 1
                        app(n)
                    n = p - st
                    if not g[n]:
                        g[n] = 1
                        app(n)
                    n = p + st
                    if not g[n]:
                        g[n] = 1
                        app(n)
                if e in nxt:
                    return d
                frontier = nxt
            return -1
        if len(ff) <= len(fb):
            df += 1
            nxt = []
            app = nxt.append
            g = ga
            for p in ff:
                n = p - 1
                if not g[n]:
                    g[n] = 1
                    app(n)
                n = p + 1
                if not g[n]:
                    g[n] = 1
                    app(n)
                n = p - st
                if not g[n]:
                    g[n] = 1
                    app(n)
                n = p + st
                if not g[n]:
                    g[n] = 1
                    app(n)
            if any(map(gb.__getitem__, nxt)):
                return df + db
            if not nxt:
                return -1
            ff = nxt
        else:
            db += 1
            nxt = []
            app = nxt.append
            g = gb
            for p in fb:
                n = p - 1
                if not g[n]:
                    g[n] = 1
                    app(n)
                n = p + 1
                if not g[n]:
                    g[n] = 1
                    app(n)
                n = p - st
                if not g[n]:
                    g[n] = 1
                    app(n)
                n = p + st
                if not g[n]:
                    g[n] = 1
                    app(n)
            if any(map(ga.__getitem__, nxt)):
                return df + db
            if not nxt:
                return -1
            fb = nxt


def solve(b):
    """Answer for one maze given as bytes (no trailing blank line)."""
    n = len(b)
    if n < 6000:
        g, st, s, e = _grid(b)
        return _plain(g, st, s, e)
    if b.count(35) * 100 > n * 52:
        return _bidir(b)
    g, st, s, e = _grid(b)
    if len(g) >= 524288:  # entry packing guard; spec stays below this
        return _bidir(b)
    ans = _probe(bytearray(g), st, s, e)
    if ans is not None:
        return ans
    ans = _bucket(g, st, s, e)
    if ans is not None:
        return ans
    return _bidir(b)


def main():
    try:
        names = os.listdir("/input")
    except OSError:
        names = []
    if names:
        name = names[0]
        with open("/input/" + name, "rb") as fh:
            data = fh.read()
    else:
        import sys
        data = sys.stdin.buffer.read()
        name = None
    answers = [str(solve(chunk[:-1] if chunk.endswith(b"\n") else chunk))
               for chunk in data.split(b"\n\n") if chunk]
    out = ("\n".join(answers) + "\n").encode()
    if name is not None:
        out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
        with open("/output/" + out_name, "wb") as fh:
            fh.write(out)
    else:
        import sys
        sys.stdout.buffer.write(out)


if __name__ == "__main__":
    main()
