"""Soal 2 - Penugasan asisten: Branch and Bound (matriks tereduksi) dan Program Dinamis.

NIM L0125109 -> d2 = 0, sehingga C(a,1) = 11 - 0 = 11 dan C(c,3) = 0 + 2 = 2.
"""
from itertools import permutations
from functools import lru_cache

INF = float("inf")
D2 = 0
ASISTEN = ["a", "b", "c", "d"]
C = [
    [11 - D2, 9, 13, 9],
    [12, 2, 14, 12],
    [10, 12, D2 + 2, 5],
    [12, 3, 12, 13],
]
N = 4


def reduce(M):
    """Reduksi baris dahulu lalu kolom. Mengembalikan (matriks baru, r, rincian)."""
    M = [row[:] for row in M]
    detail_row, detail_col = [], []
    r = 0
    for i in range(N):
        finite = [x for x in M[i] if x != INF]
        m = min(finite) if finite else 0
        if finite and m > 0:
            M[i] = [x - m if x != INF else INF for x in M[i]]
            r += m
        detail_row.append(m if finite else None)
    for j in range(N):
        col = [M[i][j] for i in range(N) if M[i][j] != INF]
        m = min(col) if col else 0
        if col and m > 0:
            for i in range(N):
                if M[i][j] != INF:
                    M[i][j] -= m
            r += m
        detail_col.append(m if col else None)
    return M, r, detail_row, detail_col


class Node:
    def __init__(self, no, parent, level, assign, M, cost):
        self.no, self.parent, self.level = no, parent, level
        self.assign = assign  # list kelas (0-based) untuk asisten 0..level-1
        self.M, self.cost = M, cost
        self.children = []
        self.calc = ""  # rincian perhitungan c-hat
        self.reduce_info = None


def branch_and_bound():
    M0, r0, dr, dc = reduce(C)
    root = Node(1, None, 0, [], M0, r0)
    root.reduce_info = (dr, dc, r0)
    root.calc = f"ĉ(1) = r = {r0}"
    nodes = [root]
    live = [root]
    log = []  # per iterasi: (E-node, anak, simpul hidup setelahnya)
    counter = 1
    while True:
        E = min(live, key=lambda n: (n.cost, n.no))
        live.remove(E)
        if E.level == N:
            log.append((E, [], None))
            return E, nodes, log
        i = E.level
        kids = []
        for j in range(N):
            if j in E.assign:
                continue
            counter += 1
            Mc = [row[:] for row in E.M]
            aij = E.M[i][j]
            for jj in range(N):
                Mc[i][jj] = INF
            for ii in range(N):
                Mc[ii][j] = INF
            Mr, r, dr, dc = reduce(Mc)
            cost = E.cost + aij + r
            child = Node(counter, E, E.level + 1, E.assign + [j], Mr, cost)
            child.reduce_info = (dr, dc, r)
            child.calc = f"ĉ({counter}) = ĉ({E.no}) + A({ASISTEN[i]},{j + 1}) + r = {E.cost} + {aij} + {r} = {cost}"
            E.children.append(child)
            kids.append(child)
            nodes.append(child)
            live.append(child)
        log.append((E, kids, sorted(live, key=lambda n: (n.cost, n.no))))


def label(node):
    if node.level == 0:
        return "akar"
    return ", ".join(f"{ASISTEN[k]}→K{c + 1}" for k, c in enumerate(node.assign))


# ---------------------------------------------------------------------------
# Program dinamis: f(k, S) = min_{j in S} { C[k][j] + f(k+1, S - {j}) }, f(5, ∅) = 0
# ---------------------------------------------------------------------------

def dynamic_programming():
    table = {}  # (k, frozenset S) -> (nilai, j*, rincian)

    @lru_cache(maxsize=None)
    def f(k, S):
        if k == N:  # setelah asisten terakhir
            return 0
        best, bj, parts = INF, None, []
        for j in sorted(S):
            v = C[k][j] + f(k + 1, S - frozenset([j]))
            parts.append((j, C[k][j], f(k + 1, S - frozenset([j])), v))
            if v < best:
                best, bj = v, j
        table[(k, S)] = (best, bj, parts)
        return best

    full = frozenset(range(N))
    opt = f(0, full)
    # rekonstruksi
    S, assign = full, []
    for k in range(N):
        _, j, _ = table[(k, S)]
        assign.append(j)
        S = S - frozenset([j])
    return opt, assign, table


def brute_force():
    res = []
    for p in permutations(range(N)):
        res.append((sum(C[i][p[i]] for i in range(N)), p))
    res.sort()
    return res


def fmt(M):
    return "\n".join(" ".join("∞" if x == INF else f"{x:>2}" for x in row) for row in M)


if __name__ == "__main__":
    import sys
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")  # console Windows (cp1252) tidak bisa mencetak ∞, →, ≥
    print("Matriks ongkos (d2 = %d):\n%s\n" % (D2, fmt(C)))
    best, nodes, log = branch_and_bound()
    for E, kids, live in log:
        print(f"Simpul-E {E.no} ({label(E)}), ĉ = {E.cost}")
        print(fmt(E.M))
        if not kids:
            print("  -> daun, berhenti")
            break
        for k in kids:
            dr, dc, r = k.reduce_info
            print(f"   anak {k.no} [{label(k)}]: {k.calc}  (baris {dr}, kolom {dc})")
        print("  simpul hidup:", [(n.no, n.cost) for n in live])
        print()
    print("Penugasan optimum:", label(best), "total =", best.cost,
          "| simpul dibangkitkan =", len(nodes))

    opt, assign, table = dynamic_programming()
    print("\nDP optimum:", opt, [f"{ASISTEN[k]}→K{j + 1}" for k, j in enumerate(assign)])
    for (k, S), (v, j, parts) in sorted(table.items(), key=lambda t: (-t[0][0], sorted(t[0][1]))):
        Ss = "{" + ",".join(str(x + 1) for x in sorted(S)) + "}"
        print(f"  f({k + 1},{Ss}) = {v}, j* = {j + 1}  ", [(p[0] + 1, p[3]) for p in parts])
    print("\nStatus DP:", len(table))

    bf = brute_force()
    print("\nBrute force 5 terbaik:", [(c, [x + 1 for x in p]) for c, p in bf[:5]])
