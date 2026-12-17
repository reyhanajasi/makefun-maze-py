import os

# Translate tables (built once): free cell -> '1', wall/newline -> '0'
# (newline kept in _T01NL so rows can be split after translating).
_T01 = bytes(49 if c in b".SE" else 48 for c in range(256))
_T01NL = bytes(10 if c == 10 else 49 if c in b".SE" else 48 for c in range(256))
# Wall state table: '#' and '\n' -> 1 (blocked), everything else -> 0.
_TW = bytes(1 if c in b"#\n" else 0 for c in range(256))
# Reset table: erase the B-side marks (3 -> 0), keep wall/A marks.
_TRESET = bytes(0 if c == 3 else c for c in range(256))


def _contact(q, other_q, other_bounds, d_cur):
    """Exact distance via a contact cell: look its level up in the
    other side's queue (C-speed index search, once per solve)."""
    idx = other_q.index(q)
    lo, hi = 0, len(other_bounds) - 1
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if other_bounds[mid] <= idx:
            lo = mid
        else:
            hi = mid - 1
    return d_cur + lo


def _percell(chunk, W, s, e):
    """Per-cell BFS for corridor/dense mazes.

    Starts bidirectional (expand the smaller frontier) as a probe:
    if one side's component is tiny it exhausts or stays much smaller
    and bidirectional finishes the job (dense no-path case).  If the
    frontiers stay balanced past a probe budget, commit to plain
    unidirectional BFS from S (perfect-maze case, where bidirectional
    bookkeeping only adds overhead) by erasing the B-side marks.
    The chunk keeps its newline column (stride W = C+1) as a wall and
    a wall row is padded above/below, so neighbours are always in
    bounds and row wrap is impossible.
    """
    st = bytearray(b"\x01" * W)
    st += chunk.translate(_TW)
    st += b"\x01" * W
    s += W
    e += W
    st[s] = 2
    st[e] = 3
    qa = [s]
    qb = [e]
    ha = hb = 0
    ea = eb = 1
    da = db = 0
    bounds_a = [0]
    bounds_b = [0]
    while ha < ea and hb < eb:
        if len(qa) + len(qb) > 4000:
            fa = ea - ha
            fb = eb - hb
            if fa < 4 * fb and fb < 4 * fa:
                break  # balanced: commit to unidirectional below
            # else: lopsided, keep going bidirectional to the end
        if ea - ha <= eb - hb:
            da += 1
            bounds_a.append(ea)
            ap = qa.append
            while ha < ea:
                p = qa[ha]
                ha += 1
                q = p + 1
                v = st[q]
                if not v:
                    st[q] = 2
                    ap(q)
                elif v == 3:
                    return _contact(q, qb, bounds_b, da)
                q = p + W
                v = st[q]
                if not v:
                    st[q] = 2
                    ap(q)
                elif v == 3:
                    return _contact(q, qb, bounds_b, da)
                q = p - 1
                v = st[q]
                if not v:
                    st[q] = 2
                    ap(q)
                elif v == 3:
                    return _contact(q, qb, bounds_b, da)
                q = p - W
                v = st[q]
                if not v:
                    st[q] = 2
                    ap(q)
                elif v == 3:
                    return _contact(q, qb, bounds_b, da)
            ea = len(qa)
        else:
            db += 1
            bounds_b.append(eb)
            ap = qb.append
            while hb < eb:
                p = qb[hb]
                hb += 1
                q = p + 1
                v = st[q]
                if not v:
                    st[q] = 3
                    ap(q)
                elif v == 2:
                    return _contact(q, qa, bounds_a, db)
                q = p + W
                v = st[q]
                if not v:
                    st[q] = 3
                    ap(q)
                elif v == 2:
                    return _contact(q, qa, bounds_a, db)
                q = p - 1
                v = st[q]
                if not v:
                    st[q] = 3
                    ap(q)
                elif v == 2:
                    return _contact(q, qa, bounds_a, db)
                q = p - W
                v = st[q]
                if not v:
                    st[q] = 3
                    ap(q)
                elif v == 2:
                    return _contact(q, qa, bounds_a, db)
            eb = len(qb)
    else:
        return -1
    # Commit: erase B marks, continue plain BFS from the A frontier.
    st = bytearray(st.translate(_TRESET))
    q = qa
    ap = q.append
    head = ha
    level_end = ea
    d = da
    while head < level_end:
        while head < level_end:
            p = q[head]
            head += 1
            qq = p + 1
            if not st[qq]:
                st[qq] = 2
                ap(qq)
            qq = p + W
            if not st[qq]:
                st[qq] = 2
                ap(qq)
            qq = p - 1
            if not st[qq]:
                st[qq] = 2
                ap(qq)
            qq = p - W
            if not st[qq]:
                st[qq] = 2
                ap(qq)
        d += 1
        if st[e]:
            return d
        level_end = len(q)
    return -1


def _half(chunk, C, R, sr, sc, er, ec, cap, man):
    """Half-width bipartite bitboard BFS.

    Cells are split by colour and row parity into four sub-grids
    (black/white x even/odd row), each about a quarter of the maze.
    A layer expands the two frontier sub-grids of one colour into the
    two sub-grids of the other colour with a few big-int shifts/ANDs;
    a separator wall bit per sub-grid row stops horizontal wrap.
    Returns the distance, -1 for no path, or None if the layer cap is
    exceeded (caller falls back to per-cell BFS).
    """
    # Source = topmost endpoint so frontier ints grow from small.
    if er < sr:
        sr, sc, er, ec = er, ec, sr, sc
    rows = chunk.translate(_T01NL).split(b"\n")
    if C & 1:
        rows = [r + b"0" for r in rows]
        C += 1
    if R & 1:
        rows.append(b"0" * C)
        R += 1
    Hp = C // 2 + 1  # sub-grid stride incl. separator bit
    BE = int(b"0".join([r[0::2] for r in rows[0::2]])[::-1], 2)
    BO = int(b"0".join([r[1::2] for r in rows[1::2]])[::-1], 2)
    WE = int(b"0".join([r[1::2] for r in rows[0::2]])[::-1], 2)
    WO = int(b"0".join([r[0::2] for r in rows[1::2]])[::-1], 2)

    sbit = 1 << ((sr // 2) * Hp + sc // 2)
    tbit = 1 << ((er // 2) * Hp + ec // 2)
    black = (sr + sc) & 1 == 0
    tgt_black = (er + ec) & 1 == 0
    tgt_even = er & 1 == 0
    if black:
        av1, av2, oav1, oav2 = WE, WO, BE, BO
    else:
        av1, av2, oav1, oav2 = BE, BO, WE, WO
    if sr & 1:
        f1, f2 = 0, sbit
        oav2 ^= sbit
    else:
        f1, f2 = sbit, 0
        oav1 ^= sbit
    d = 0
    while f1 or f2:
        # Expand in blocks of 32 layers without testing the target bit
        # each layer; if the target was consumed inside the block,
        # replay the block layer by layer to get the exact distance.
        saved = (f1, f2, av1, av2, oav1, oav2, d, black)
        for _ in range(32):
            if black:  # BE,BO -> WE,WO
                h = f1 | f2
                g1 = (h | (f1 >> 1) | (f2 << Hp)) & av1
                g2 = (h | (f1 >> Hp) | (f2 << 1)) & av2
            else:  # WE,WO -> BE,BO
                h = f1 | f2
                g1 = (h | (f1 << 1) | (f2 << Hp)) & av1
                g2 = (h | (f1 >> Hp) | (f2 >> 1)) & av2
            av1 ^= g1
            av2 ^= g2
            d += 1
            f1, f2, av1, av2, oav1, oav2 = g1, g2, oav1, oav2, av1, av2
            black = not black
            if not (f1 or f2):
                break
        # Was the target cell consumed during this block?
        if tgt_black == black:
            tav = oav1 if tgt_even else oav2
        else:
            tav = av1 if tgt_even else av2
        if not tav & tbit:
            f1, f2, av1, av2, oav1, oav2, d, black = saved
            while True:
                if black:
                    h = f1 | f2
                    g1 = (h | (f1 >> 1) | (f2 << Hp)) & av1
                    g2 = (h | (f1 >> Hp) | (f2 << 1)) & av2
                else:
                    h = f1 | f2
                    g1 = (h | (f1 << 1) | (f2 << Hp)) & av1
                    g2 = (h | (f1 >> Hp) | (f2 >> 1)) & av2
                av1 ^= g1
                av2 ^= g2
                d += 1
                if (not black) == tgt_black and (g1 if tgt_even else g2) & tbit:
                    return d
                f1, f2, av1, av2, oav1, oav2 = g1, g2, oav1, oav2, av1, av2
                black = not black
        if not (f1 or f2):
            return -1
        if d > cap:
            return None
        if d > man + 256 and f1.bit_count() + f2.bit_count() < 32:
            return None  # narrow corridor: per-cell BFS is cheaper
    return -1


def _junctions(chunk, W):
    """Count cells with >=3 free neighbours, via bit-plane addition."""
    F = int(chunk.translate(_T01)[::-1], 2)
    A = (F << 1) & F
    B = (F >> 1) & F
    Cc = (F << W) & F
    D = (F >> W) & F
    s1 = A ^ B
    c1 = A & B
    s2 = Cc ^ D
    c2 = Cc & D
    deg3 = (c1 & c2) | ((c1 | c2 | (s1 & s2)) & (s1 ^ s2))
    return deg3.bit_count()


def _walk(chunk, W, C, s, e, free):
    """Shortest path when every cell has degree <=2 (single corridor).

    The S component is a simple path or cycle, so walk it in each
    initial direction and take the best arrival at E.  Long straight
    runs are jumped with bytes.find (no side branch can exist along a
    run, or that cell would have degree 3).
    """
    st = bytearray(b"\x01" * W)
    st += chunk.translate(_TW)
    st += b"\x01" * W
    s += W
    e += W
    best = -1
    for delta0 in (1, -1, W, -W):
        q0 = s + delta0
        if st[q0]:
            continue
        prev = s
        p = q0
        dist = 1
        prev_delta = delta0
        run = 0
        while True:
            if p == e:
                if best < 0 or dist < best:
                    best = dist
                break
            if dist > free + 2:
                break
            nxt = -1
            ndelta = 0
            for delta in (1, -1, W, -W):
                q = p + delta
                if q != prev and not st[q]:
                    nxt = q
                    ndelta = delta
                    break
            if nxt < 0:
                break
            if ndelta == prev_delta:
                run += 1
            else:
                run = 0
            if run >= 4:
                pc = p - W
                ec = e - W
                sc_ = s - W
                t = 0
                t_e = -1
                t_s = -1
                if ndelta == 1:
                    row_end = pc - pc % W + C
                    wall = chunk.find(b"#", pc + 1, row_end)
                    end = wall - 1 if wall >= 0 else row_end - 1
                    t = end - pc
                    if pc < ec <= end:
                        t_e = ec - pc
                    if pc < sc_ <= end:
                        t_s = sc_ - pc
                elif ndelta == -1:
                    row_start = pc - pc % W
                    wall = chunk.rfind(b"#", row_start, pc)
                    end = wall + 1 if wall >= 0 else row_start
                    t = pc - end
                    if end <= ec < pc:
                        t_e = pc - ec
                    if end <= sc_ < pc:
                        t_s = pc - sc_
                elif ndelta == W:
                    col = chunk[pc::W]
                    wall = col.find(b"#", 1)
                    t = wall - 1 if wall >= 0 else len(col) - 1
                    if ec > pc and ec % W == pc % W and (ec - pc) // W <= t:
                        t_e = (ec - pc) // W
                    if sc_ > pc and sc_ % W == pc % W and (sc_ - pc) // W <= t:
                        t_s = (sc_ - pc) // W
                else:
                    col = chunk[pc::-W]
                    wall = col.find(b"#", 1)
                    t = wall - 1 if wall >= 0 else len(col) - 1
                    if ec < pc and ec % W == pc % W and (pc - ec) // W <= t:
                        t_e = (pc - ec) // W
                    if sc_ < pc and sc_ % W == pc % W and (pc - sc_) // W <= t:
                        t_s = (pc - sc_) // W
                if t_e > 0 and (t_s < 0 or t_e < t_s):
                    dist += t_e
                    if best < 0 or dist < best:
                        best = dist
                    break
                if t_s > 0:
                    break  # walked the cycle back to S without finding E
                if t > 1:
                    prev = p + (t - 1) * ndelta
                    p = p + t * ndelta
                    dist += t
                    prev_delta = ndelta
                    run = 0
                    continue
            prev, p, dist, prev_delta = p, nxt, dist + 1, ndelta
    return best


def solve(chunk):
    nl = chunk.find(b"\n")
    C = nl if nl >= 0 else len(chunk)
    W = C + 1
    R = (len(chunk) + 1) // W if nl >= 0 else 1
    s = chunk.find(83)  # 'S'
    e = chunk.find(69)  # 'E'
    sr, sc = divmod(s, W)
    er, ec = divmod(e, W)
    man = abs(sr - er) + abs(sc - ec)
    if man == 1:
        return 1
    walls = chunk.count(35)  # '#'
    if walls == 0:
        return man
    n = R * C
    if n <= 400:
        return _percell(chunk, W, s, e)
    if walls * 5 < n * 2:  # density < 0.40: short relative distance
        cap = 3 * man + 600
        if n < 50000 and cap < 4000:
            cap = 4000
        r = _half(chunk, C, R, sr, sc, er, ec, cap, man)
        if r is not None:
            return r
        return _percell(chunk, W, s, e)
    free = n - walls
    if free > 20000 and _junctions(chunk, W) == 0:
        return _walk(chunk, W, C, s, e, free)
    return _percell(chunk, W, s, e)


def main():
    indir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    outdir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    name = os.listdir(indir)[0]
    with open(os.path.join(indir, name), "rb") as fh:
        data = fh.read()
    if b"\r" in data:
        data = data.replace(b"\r\n", b"\n")
    out = "\n".join(str(solve(c)) for c in data.strip().split(b"\n\n")) + "\n"
    base = name[:-3] if name.endswith(".in") else name
    try:
        fh = open(os.path.join(outdir, base + ".out"), "w")
    except OSError:
        os.makedirs(outdir, exist_ok=True)
        fh = open(os.path.join(outdir, base + ".out"), "w")
    fh.write(out)
    fh.close()
    os._exit(0)


if __name__ == "__main__":
    main()
