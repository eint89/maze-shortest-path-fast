import os

# Shortest path in grid mazes. Two engines, chosen per maze:
#  - bit-parallel BFS: the whole grid is one big integer, one bit per
#    cell (newline cells are wall bits, so rows cannot wrap). A level
#    is a handful of C-speed shifts/ors on that integer. This wins
#    when the path is short compared with the grid area (open grids,
#    pillars, light random walls, rooms).
#  - per-cell BFS over a list of byte values, frontier by frontier.
#    This wins on corridors and perfect mazes, where the path is
#    thousands of levels long but each level holds few cells.
# The bit-parallel engine is only attempted when the Manhattan lower
# bound says it should win and the maze is mostly open (corridor
# mazes are about half wall), and it is abandoned for the per-cell
# engine if it runs past a level cap, so a twisty maze can waste at
# most a bounded slice of work before the fallback takes over.

# Translate table: open cells ('.', 'S', 'E') -> '1', everything else
# ('#', newline) -> '0', so int(translated, 2) is the open-cell mask.
_BITS = bytes(49 if i in (46, 83, 69) else 48 for i in range(256))


def solve_bitset(chunk, stride, s, e, cap):
    """Level BFS on a big-integer bitmask. Returns the distance, -1
    when unreachable, or None when the level cap is exceeded."""
    data = chunk + b"\n"
    unseen = int(data.translate(_BITS), 2)
    top = len(data) - 1
    frontier = 1 << (top - s)
    target = 1 << (top - e)
    unseen ^= frontier
    d = 0
    while frontier:
        if frontier & target:
            return d
        if d == cap:
            return None
        d += 1
        frontier = (
            (frontier << 1)
            | (frontier >> 1)
            | (frontier << stride)
            | (frontier >> stride)
        ) & unseen
        unseen ^= frontier
    return -1


def solve_cells(chunk, stride, s, e, bidir):
    """Per-cell BFS. The grid is a list of byte values padded with a
    wall row above and below; the newline at each row end is the
    side wall, so neighbour indices p-1, p+1, p-stride, p+stride
    never wrap. Open unvisited cells are exactly the values > 35
    ('.'=46, 'S'=83, 'E'=69); '#' and newline are <= 35."""
    pad = b"#" * stride
    g = list(pad + chunk + b"\n" + pad)
    s += stride
    e += stride
    if not bidir:
        g[s] = 35
        g[e] = 36  # exit sentinel, still > 35 so it reads as open
        q = [s]
        d = 0
        while q:
            d += 1
            nq = []
            ap = nq.append
            for p in q:
                n = p - 1
                v = g[n]
                if v > 35:
                    if v == 36:
                        return d
                    g[n] = 35
                    ap(n)
                n = p + 1
                v = g[n]
                if v > 35:
                    if v == 36:
                        return d
                    g[n] = 35
                    ap(n)
                n = p - stride
                v = g[n]
                if v > 35:
                    if v == 36:
                        return d
                    g[n] = 35
                    ap(n)
                n = p + stride
                v = g[n]
                if v > 35:
                    if v == 36:
                        return d
                    g[n] = 35
                    ap(n)
            q = nq
        return -1
    # Bidirectional: expand the smaller frontier, one full level at
    # a time. Marks: 0 = reached from S, 1 = reached from E. The
    # first step onto a cell marked by the other side is exact:
    # that cell must sit in the other side's current frontier (any
    # older cell would already have expanded onto this side), so
    # the total is da + db with da/db the two frontier depths.
    g[s] = 0
    g[e] = 1
    qa = [s]
    qb = [e]
    da = 0
    db = 0
    while qa and qb:
        if len(qa) <= len(qb):
            da += 1
            nq = []
            ap = nq.append
            for p in qa:
                n = p - 1
                v = g[n]
                if v > 35:
                    g[n] = 0
                    ap(n)
                elif v == 1:
                    return da + db
                n = p + 1
                v = g[n]
                if v > 35:
                    g[n] = 0
                    ap(n)
                elif v == 1:
                    return da + db
                n = p - stride
                v = g[n]
                if v > 35:
                    g[n] = 0
                    ap(n)
                elif v == 1:
                    return da + db
                n = p + stride
                v = g[n]
                if v > 35:
                    g[n] = 0
                    ap(n)
                elif v == 1:
                    return da + db
            qa = nq
        else:
            db += 1
            nq = []
            ap = nq.append
            for p in qb:
                n = p - 1
                v = g[n]
                if v > 35:
                    g[n] = 1
                    ap(n)
                elif v == 0:
                    return da + db
                n = p + 1
                v = g[n]
                if v > 35:
                    g[n] = 1
                    ap(n)
                elif v == 0:
                    return da + db
                n = p - stride
                v = g[n]
                if v > 35:
                    g[n] = 1
                    ap(n)
                elif v == 0:
                    return da + db
                n = p + stride
                v = g[n]
                if v > 35:
                    g[n] = 1
                    ap(n)
                elif v == 0:
                    return da + db
            qb = nq
    return -1


def probe(chunk, stride, s, e, budget):
    """Bounded bidirectional search on a bytearray copy. Returns the
    exact answer when the two sides meet or one side's component is
    exhausted within the expansion budget (S or E shut in a small
    pocket, dense no-path mazes), else None. This guards the
    bit-parallel engine, which would otherwise sweep the whole grid
    level by level just to learn that E is enclosed."""
    pad = b"#" * stride
    g = bytearray(pad + chunk + b"\n" + pad)
    s += stride
    e += stride
    g[s] = 0
    g[e] = 1
    qa = [s]
    qb = [e]
    da = 0
    db = 0
    spent = 0
    while qa and qb:
        if len(qa) <= len(qb):
            da += 1
            spent += len(qa)
            if spent > budget:
                return None
            nq = []
            ap = nq.append
            for p in qa:
                n = p - 1
                v = g[n]
                if v > 35:
                    g[n] = 0
                    ap(n)
                elif v == 1:
                    return da + db
                n = p + 1
                v = g[n]
                if v > 35:
                    g[n] = 0
                    ap(n)
                elif v == 1:
                    return da + db
                n = p - stride
                v = g[n]
                if v > 35:
                    g[n] = 0
                    ap(n)
                elif v == 1:
                    return da + db
                n = p + stride
                v = g[n]
                if v > 35:
                    g[n] = 0
                    ap(n)
                elif v == 1:
                    return da + db
            qa = nq
        else:
            db += 1
            spent += len(qb)
            if spent > budget:
                return None
            nq = []
            ap = nq.append
            for p in qb:
                n = p - 1
                v = g[n]
                if v > 35:
                    g[n] = 1
                    ap(n)
                elif v == 0:
                    return da + db
                n = p + 1
                v = g[n]
                if v > 35:
                    g[n] = 1
                    ap(n)
                elif v == 0:
                    return da + db
                n = p - stride
                v = g[n]
                if v > 35:
                    g[n] = 1
                    ap(n)
                elif v == 0:
                    return da + db
                n = p + stride
                v = g[n]
                if v > 35:
                    g[n] = 1
                    ap(n)
                elif v == 0:
                    return da + db
            qb = nq
    return -1


def solve(chunk):
    if chunk.endswith(b"\n"):
        chunk = chunk[:-1]
    nl = chunk.find(b"\n")
    cols = len(chunk) if nl < 0 else nl
    stride = cols + 1
    s = chunk.find(83)
    e = chunk.find(69)
    cells = len(chunk) - chunk.count(b"\n")
    open_cells = chunk.count(b".") + 2
    sr, sc = divmod(s, stride)
    er, ec = divmod(e, stride)
    manhattan = abs(sr - er) + abs(sc - ec)
    # Cheap exact probe first: settles enclosed/small-component
    # mazes and every small maze outright.
    ans = probe(chunk, stride, s, e, 2500)
    if ans is not None:
        return ans
    # Bit-parallel attempt only when mostly open (corridor mazes are
    # ~half wall and have very long paths) and the Manhattan bound
    # predicts it beats touching every open cell in Python.
    if open_cells * 100 >= cells * 68 and manhattan * cells < 1500 * open_cells:
        cap = manhattan + manhattan // 3 + 40
        ans = solve_bitset(chunk, stride, s, e, cap)
        if ans is not None:
            return ans
    return solve_cells(chunk, stride, s, e, open_cells * 100 >= cells * 68)


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    name = os.listdir(in_dir)[0]
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    answers = [str(solve(chunk)) for chunk in data.split(b"\n\n") if chunk]
    base = name.rsplit(".", 1)[0] if "." in name else name
    with open(os.path.join(out_dir, base + ".out"), "w") as fh:
        fh.write("\n".join(answers) + "\n")


main()
