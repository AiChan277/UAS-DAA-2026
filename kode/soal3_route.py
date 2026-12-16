"""Soal 3 - Route planning ambulan: UCS dan A*.
"""
import heapq
import itertools

D3 = 9
TOL = 2 * D3 + 4
EDGES = [
    ("S", "A", 5), ("S", "B", 9), ("A", "C", 3), ("A", "D", 11),
    ("B", "D", 10), ("C", "E", 4), ("C", "T", 11), ("D", "E", 11),
    ("E", "T", 6), ("B", "T", TOL),
]
H = {"S": 12, "A": 10, "B": 15, "C": 8, "D": 14, "E": 5, "T": 0}

G = {}
for u, v, w in EDGES:
    G.setdefault(u, {})[v] = w
    G.setdefault(v, {})[u] = w


def notation(path, g):
    """Notasi simpul_jalur-g, mis. D_SA-16."""
    node = path[-1]
    sub = "".join(path[:-1])
    return f"{node}_{sub}-{g}" if sub else f"{node}-{g}"


def search(h=None, goal="T", start="S"):
    """UCS bila h None, A* bila h diberikan. Mengembalikan (jalur, g, langkah, ekspansi)."""
    hf = (lambda n: 0) if h is None else (lambda n: h[n])
    order = itertools.count()
    agenda = [(hf(start), next(order), 0, [start])]
    steps = []
    expanded = 0
    while agenda:
        f, _, g, path = heapq.heappop(agenda)
        node = path[-1]
        if node == goal:
            steps.append((path, g, f, [], snapshot(agenda, hf), True))
            return path, g, steps, expanded
        expanded += 1
        kids = []
        for nb in sorted(G[node]):
            if nb in path:
                continue
            g2 = g + G[node][nb]
            heapq.heappush(agenda, (g2 + hf(nb), next(order), g2, path + [nb]))
            kids.append((path + [nb], g2, g2 + hf(nb)))
        steps.append((path, g, f, kids, snapshot(agenda, hf), False))
    return None, None, steps, expanded


def snapshot(agenda, hf):
    return [(p, g, f) for f, _, g, p in sorted(agenda)]


def true_cost_to(goal="T"):
    """h*(n): Dijkstra dari T (graf tak berarah)."""
    dist = {n: float("inf") for n in G}
    dist[goal] = 0
    pq = [(0, goal)]
    while pq:
        d, u = heapq.heappop(pq)
        if d > dist[u]:
            continue
        for v, w in G[u].items():
            if d + w < dist[v]:
                dist[v] = d + w
                heapq.heappush(pq, (dist[v], v))
    return dist


def fmt_item(p, g, f, astar):
    s = notation(p, g)
    return f"{s} (f={f})" if astar else s


if __name__ == "__main__":
    import sys
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")  # console Windows (cp1252) tidak bisa mencetak ∞, →, ≥
    print(f"d3 = {D3}, tol B-T = {TOL}\n")
    for name, h in (("UCS", None), ("A*", H)):
        path, g, steps, exp = search(h)
        print(f"== {name} ==")
        for n, (p, gg, f, kids, live, done) in enumerate(steps, 1):
            e = fmt_item(p, gg, f, h is not None)
            if done:
                print(f"{n}. ambil {e} -> TUJUAN")
            else:
                print(f"{n}. E={e}; anak={[fmt_item(*k, h is not None) for k in kids]}")
                print(f"   agenda: {[fmt_item(*x, h is not None) for x in live]}")
        print(f"Rute {'-'.join(path)}, waktu {g} menit, diekspansi {exp}\n")

    hs = true_cost_to()
    print("h* :", hs)
    print("adm:", {n: H[n] <= hs[n] for n in G})
    print("konsisten:", all(abs(H[u] - H[v]) <= w for u, v, w in EDGES))

    # h(B) admissible untuk semua d3: h*(B) minimum saat d3 = 0
    for d in range(10):
        t = 2 * d + 4
        EDGES_D = [(u, v, (t if {u, v} == {"B", "T"} else w)) for u, v, w in EDGES]
        Gd = {}
        for u, v, w in EDGES_D:
            Gd.setdefault(u, {})[v] = w
            Gd.setdefault(v, {})[u] = w
        G_backup, G = G, Gd
        hs_d = true_cost_to()
        G = G_backup
        bad = [n for n in H if H[n] > hs_d[n]]
        print(f"d3={d}: tol={t:>2}, h*={hs_d}, tidak admissible: {bad}")

    H2 = dict(H, B=4)
    path, g, steps, exp = search(H2)
    print("\nA* dengan h(B)=4:", "-".join(path), g, "ekspansi", exp)
    for n, (p, gg, f, kids, live, done) in enumerate(steps, 1):
        print(f"  {n}. {fmt_item(p, gg, f, True)} {'TUJUAN' if done else ''} agenda={[fmt_item(*x, True) for x in live]}")
