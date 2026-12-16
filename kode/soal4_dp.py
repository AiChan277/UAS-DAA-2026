"""Soal 4 - Dari proyek tim ke analisis individu.

d1 = 9 -> d1 mod 4 = 1 (branch and bound). Algoritma tim (Kelompok 10) sudah memakai
Least-Cost Branch and Bound, jadi paradigma pembanding pindah ke berikutnya:
2 = PROGRAM DINAMIS.

Instansi kecil (n = 6) diambil dari data proyek (bst-route-planning/data/*.csv):
enam halte-simpul (hub) di sekitar Solo Balapan. Setiap sisi instansi adalah satu ruas
koridor antar-hub pada graf proyek; bobotnya = jumlah distance_km semua sisi edges.csv
di sepanjang ruas itu (halte perantara berderajat 2 dilewati tanpa percabangan).

Program dinamis (bentuk Bellman-Ford, mundur ke tujuan):
  f_k(v) = jarak minimum dari v ke t memakai paling banyak k ruas
  basis   f_0(t) = 0, f_0(v) = inf untuk v != t
  rekurens f_k(v) = min( f_{k-1}(v), min_{u in N(v)} [ w(v,u) + f_{k-1}(u) ] )
  jawaban f_{n-1}(s)
"""
import math
import os
import sys
import heapq
import itertools
import collections

HERE = os.path.dirname(os.path.abspath(__file__))
PROJ = os.path.abspath(os.path.join(HERE, "..", "..", "bst-route-planning"))
sys.path.insert(0, os.path.join(PROJ, "src"))

from transit_graph import TransitGraph  # noqa: E402
import algorithms  # noqa: E402

HUBS = ["Kota Barat", "Stadion Manahan", "Solo Balapan", "Terminal Tirtonadi",
        "Margoyudan", "Panggung"]
CODE = {"Kota Barat": "KB", "Stadion Manahan": "SM", "Solo Balapan": "SB",
        "Terminal Tirtonadi": "TT", "Margoyudan": "MG", "Panggung": "PG"}
SOURCE, TARGET = "Kota Barat", "Panggung"


def load_full():
    return TransitGraph.from_csv(os.path.join(PROJ, "data", "nodes.csv"),
                                 os.path.join(PROJ, "data", "edges.csv"))


def contract(g):
    """Ruas koridor antar-hub (hub = halte berderajat != 2) beserta halte perantaranya."""
    hub = {v for v in g.name if len(g.nbrs[v]) != 2}
    seg = {}
    for h in hub:
        for v in g.nbrs[h]:
            prev, cur, d, path = h, v, g.w[(h, v)], [h, v]
            while cur not in hub:
                nxt = [x for x in g.nbrs[cur] if x != prev][0]
                d += g.w[(cur, nxt)]
                prev, cur = cur, nxt
                path.append(cur)
            key = (min(h, cur), max(h, cur))
            if h != cur and (key not in seg or d < seg[key][0]):
                seg[key] = (d, path if path[0] == key[0] else path[::-1])
    return seg


def build_instance():
    g = load_full()
    seg = contract(g)
    ids = {g.id(n): n for n in HUBS}
    edges = []
    for (a, b), (d, path) in seg.items():
        if a in ids and b in ids:
            edges.append((a, b, round(d, 3), [g.name[x] for x in path]))
    # graf kecil dalam format TransitGraph agar fungsi tim bisa dipakai apa adanya
    h = TransitGraph()
    for n in HUBS:
        i = g.id(n)
        h.name[i], h.lat[i], h.lon[i] = n, g.lat[i], g.lon[i]
        h.adj[i], h.nbrs[i] = [], []
        h.by_name[n] = i
    for a, b, d, _ in sorted(edges, key=lambda e: (HUBS.index(g.name[e[0]]), HUBS.index(g.name[e[1]]))):
        for x, y in ((a, b), (b, a)):
            h.adj[x].append((y, d, "SEG"))
            h.nbrs[x].append(y)
            h.w[(x, y)] = d
            h.corridors.setdefault((x, y), []).append("SEG")
    return g, h, edges


def dp_bellman(h, target):
    """Tabel f_k(v) dan keputusan (simpul berikutnya). Menghitung juga jumlah langkah."""
    V = [h.id(n) for n in HUBS]
    t = h.id(target)
    f = [{v: (0.0 if v == t else math.inf) for v in V}]
    nxt = [{v: None for v in V}]
    relax = 0
    for k in range(1, len(V)):
        cur, dec = {}, {}
        for v in V:
            best, arg = f[k - 1][v], nxt[k - 1][v]
            for u in h.nbrs[v]:
                relax += 1
                cand = h.w[(v, u)] + f[k - 1][u]
                if cand < best - 1e-12:
                    best, arg = cand, u
            cur[v], dec[v] = best, arg
        f.append(cur)
        nxt.append(dec)
        if cur == f[k - 1]:
            stable_at = k
            break
    else:
        stable_at = len(V) - 1
    return f, nxt, relax, stable_at


def reconstruct(h, nxt, source, target):
    k = len(nxt) - 1
    v, path = h.id(source), [h.id(source)]
    t = h.id(target)
    while v != t:
        v = nxt[k][v]
        path.append(v)
        k -= 1
    return [h.name[x] for x in path]


def bnb_trace(h, source, target):
    """Penelusuran LC-B&B dengan aturan yang sama seperti algorithms.branch_and_bound
    (tanpa penalti transfer): f = g + garis lurus, pangkas bila f >= incumbent atau
    g >= g terbaik yang sudah tercatat untuk simpul tersebut."""
    s, t = h.id(source), h.id(target)
    hv = {v: h.straight_km(v, t) for v in h.name}
    best_cost, best_g = math.inf, {s: 0.0}
    parent = {s: None}
    tie = itertools.count()
    pq = [(hv[s], 0.0, next(tie), s)]
    rows, expanded, pruned, pushes = [], 0, 0, 1
    while pq:
        f, cost, _, u = heapq.heappop(pq)
        if f >= best_cost:
            pruned += 1 + len(pq)
            rows.append((CODE[h.name[u]], round(cost, 3), round(f, 3),
                         f"f ≥ incumbent {best_cost:.3f} → berhenti, sisa {len(pq)} dipangkas", ""))
            break
        if cost > best_g.get(u, math.inf):
            rows.append((CODE[h.name[u]], round(cost, 3), round(f, 3), "entri basi, dilewati", ""))
            continue
        expanded += 1
        if u == t:
            best_cost = cost
            rows.append((CODE[h.name[u]], round(cost, 3), round(f, 3), f"tujuan → incumbent = {cost:.3f}", ""))
            continue
        kids = []
        for v, w, _ in h.adj[u]:
            nc = cost + w
            if nc + hv[v] >= best_cost or nc >= best_g.get(v, math.inf):
                pruned += 1
                kids.append(f"{CODE[h.name[v]]} dipangkas (g={nc:.3f})")
                continue
            best_g[v] = nc
            parent[v] = u
            pushes += 1
            heapq.heappush(pq, (nc + hv[v], nc, next(tie), v))
            kids.append(f"{CODE[h.name[v]]}(g={nc:.3f}, f={nc + hv[v]:.3f})")
        live = ", ".join(f"{CODE[h.name[x[3]]]}:{x[0]:.3f}" for x in sorted(pq))
        rows.append((CODE[h.name[u]], round(cost, 3), round(f, 3), "; ".join(kids), live))
    return rows, expanded, pruned, pushes, hv


def brute_paths(h, source, target):
    s, t = h.id(source), h.id(target)
    out = []

    def go(u, path, d):
        if u == t:
            out.append((round(d, 3), [CODE[h.name[x]] for x in path]))
            return
        for v in h.nbrs[u]:
            if v not in path:
                go(v, path + [v], d + h.w[(u, v)])
    go(s, [s], 0.0)
    return sorted(out)


if __name__ == "__main__":
    import sys
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")  # console Windows (cp1252) tidak bisa mencetak ∞, →, ≥
    g, h, edges = build_instance()
    print("Instansi n =", len(h.name), "sisi =", len(edges))
    for a, b, d, path in edges:
        print(f"  {CODE[g.name[a]]}-{CODE[g.name[b]]}: {d:.3f} km  ({len(path) - 1} sisi asli: {' > '.join(path)})")
    f, nxt, relax, stable = dp_bellman(h, TARGET)
    print("\nDP f_k(v):")
    for k, row in enumerate(f):
        print(f"  k={k}:", {CODE[h.name[v]]: (round(x, 3) if x < math.inf else "∞") for v, x in row.items()},
              {CODE[h.name[v]]: (CODE[h.name[x]] if x else "-") for v, x in nxt[k].items()})
    print("  stabil pada k =", stable, "relaksasi =", relax)
    print("  rute DP:", " → ".join(reconstruct(h, nxt, SOURCE, TARGET)))

    rows, exp, pruned, pushes, hv = bnb_trace(h, SOURCE, TARGET)
    print("\nh (garis lurus ke PG):", {CODE[h.name[v]]: round(x, 3) for v, x in hv.items()})
    for r in rows:
        print("  ", r)
    print("  trace: ekspansi", exp, "pangkas", pruned, "push", pushes)
    res = algorithms.branch_and_bound(h, h.id(SOURCE), h.id(TARGET))
    print("Fungsi tim branch_and_bound:", [h.name[x] for x in res.path],
          f"{h.path_distance(res.path):.3f} km, visited={res.visited_nodes}, pruned={res.pruned}, peak={res.peak_frontier}")
    dj = algorithms.dijkstra(h, h.id(SOURCE), h.id(TARGET))
    print("Dijkstra:", f"{h.path_distance(dj.path):.3f}", "visited", dj.visited_nodes)
    full = algorithms.branch_and_bound(g, g.id(SOURCE), g.id(TARGET))
    print("B&B pada graf penuh 317 simpul:", f"{g.path_distance(full.path):.3f} km",
          [g.name[x] for x in full.path])
    print("\nSemua jalur sederhana:", brute_paths(h, SOURCE, TARGET))
