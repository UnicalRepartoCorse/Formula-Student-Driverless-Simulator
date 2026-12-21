"""
Pre-trattamento del global planner: dai dati grezzi ai dati puliti per il QP. Indipendente da ROS.

Spec: sezione "Pre-trattamento della pista" di docs/Global_Path_Planner_architecture.md.
Ingressi come il nodo li riceve: coni (x, y, colore) e centerline grezza, cioè punti (x, y) senza
ordine, ripetuti e sovrapposti (i pezzi locali di centerline_node accumulati nel giro 1).

Passi della spec:
  2-3   riferimento chiuso a passo costante: closed_centerline
  1,4-6 bordi, normali, larghezze, direzioni, controllo delle normali: track_geometry
  ricampionamento a passo costante di una linea chiusa già pulita (iterazione del QP): resample_closed
"""
import numpy as np
from scipy.interpolate import CubicSpline, splev, splprep
from scipy.spatial import cKDTree

BLUE, YELLOW, ORANGE_BIG, ORANGE_SMALL = 0, 1, 2, 3


def _cell_centroids(raw, cell):
    """Media dei punti per cella di una griglia di lato cell: toglie i doppioni e sfoltisce la nuvola."""
    keys = np.floor(raw / cell).astype(np.int64)
    _, inv = np.unique(keys, axis=0, return_inverse=True)
    inv = inv.ravel()
    n = inv.max() + 1
    cnt = np.bincount(inv, minlength=n)
    return np.column_stack((np.bincount(inv, raw[:, 0], n), np.bincount(inv, raw[:, 1], n))) / cnt[:, None]


def _nn_chain(pts, start, max_jump):
    """Catena per vicino più prossimo non visitato, entro max_jump. Ritorna gli indici in ordine."""
    tree = cKDTree(pts)
    visited = np.zeros(len(pts), dtype=bool)
    order = [start]
    visited[start] = True
    while True:
        near = [j for j in tree.query_ball_point(pts[order[-1]], max_jump) if not visited[j]]
        if not near:
            return np.array(order)
        j = min(near, key=lambda k: np.hypot(*(pts[k] - pts[order[-1]])))
        visited[j] = True
        order.append(j)


def _periodic_fit(pts, smooth):
    """Spline cubica chiusa di approssimazione per pts ordinati; smooth = scarto quadratico medio ammesso (m)."""
    closed = np.vstack((pts, pts[:1]))
    tck, _ = splprep(closed.T, s=len(pts) * smooth ** 2, per=1)
    return tck


def _resample(tck, ds):
    """Punti a passo costante lungo la spline chiusa: N = round(L / ds), passo effettivo L / N."""
    u = np.linspace(0.0, 1.0, 20001)
    xy = np.column_stack(splev(u, tck))
    s = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(xy, axis=0).T))))
    n = max(int(round(s[-1] / ds)), 3)
    uq = np.interp(np.arange(n) * s[-1] / n, s, u)
    return np.column_stack(splev(uq, tck)), s[-1]


def resample_closed(R, ds):
    """Linea chiusa già pulita (ordinata, senza ripetere il primo punto) -> punti a passo ~ds lungo la spline
    chiusa d'interpolazione, che passa per tutti i punti. Parte dal primo punto di R."""
    return _resample(_periodic_fit(np.asarray(R, dtype=float), 0.0), ds)[0]


def closed_centerline(raw, cones, ds=0.5, cell=2.0, coarse_smooth=0.3, bin_len=1.0, max_offset=1.5,
                      smooth=0.05):
    """
    Centerline grezza -> riferimento chiuso, ordinato nel verso di marcia (blu a sinistra), a passo ~ds.

    raw:   (M, 2) punti della centerline grezza, in qualsiasi ordine, anche ripetuti: ogni punto conta una volta.
    cones: (K, 3) coni (x, y, colore): servono per il verso (blu a sinistra) e il punto di partenza
           (arancioni, se ci sono).

    1. Curva grossolana: medie per cella di lato cell, catena per vicinanza, spline con coarse_smooth.
       Imprecisa ma con l'ordine giusto.
    2. Tutti i punti grezzi proiettati sulla curva grossolana (scartati quelli oltre max_offset) e mediati
       per tratti di bin_len di ascissa: un punto per tratto, anche dove la centerline grezza è un fascio
       di linee parallele (curve strette), che altrimenti la spline seguirebbe a zig-zag.
    3. Spline chiusa finale sui punti medi, con scarto smooth, ricampionata a passo ~ds.

    Ritorna (P, info): P (N, 2) senza ripetere il primo punto in fondo; info con lunghezza, passo, punti
    usati, tratti. ValueError se la catena non torna all'inizio.
    """
    # Un esemplare per punto (al cm): da fermo centerline_node ripubblica la stessa centerline a 10 Hz, che
    # altrimenti domina le medie per tratto (pista C in FSDS, 2026-12-21: piega alla partenza, QP impossibile).
    # shortcut: vale solo per messaggi identici (FSDS); con la percezione vera servirà accumulare solo in movimento.
    raw = np.unique(np.round(np.asarray(raw, dtype=float)[:, :2], 2), axis=0)
    cones = np.asarray(cones, dtype=float).reshape(-1, 3)
    pts = _cell_centroids(raw, cell)
    max_jump = 1.5 * cell

    orange = cones[np.isin(cones[:, 2], (ORANGE_BIG, ORANGE_SMALL)), :2]
    anchor = orange.mean(axis=0) if len(orange) else pts[0]
    start = int(np.argmin(np.hypot(*(pts - anchor).T)))
    order = _nn_chain(pts, start, max_jump)
    gap = float(np.hypot(*(pts[order[-1]] - pts[order[0]])))
    if gap > max_jump:
        raise ValueError(f"centerline non chiusa: la catena finisce a {gap:.1f} m dall'inizio "
                         f"({len(order)}/{len(pts)} celle)")
    coarse, length0 = _resample(_periodic_fit(pts[order], coarse_smooth), 0.1)

    dist, idx = cKDTree(coarse).query(raw)
    keep = dist < max_offset
    s = idx[keep] * (length0 / len(coarse))
    b = np.floor(s / bin_len).astype(np.int64)
    n_bins = int(b.max()) + 1
    cnt = np.bincount(b, minlength=n_bins)
    sel = cnt > 0
    means = np.column_stack((np.bincount(b, raw[keep, 0], n_bins), np.bincount(b, raw[keep, 1], n_bins)))[sel]
    means /= cnt[sel, None]
    P, length = _resample(_periodic_fit(means, smooth), ds)

    # Verso di marcia: i blu devono stare a sinistra della tangente.
    blue = cones[cones[:, 2] == BLUE, :2]
    if len(blue):
        _, j = cKDTree(P).query(blue)
        t = np.roll(P, -1, axis=0)[j] - np.roll(P, 1, axis=0)[j]
        d = blue - P[j]
        if np.sum(t[:, 0] * d[:, 1] - t[:, 1] * d[:, 0] > 0) < len(blue) / 2:
            P = np.vstack((P[:1], P[:0:-1]))

    info = dict(length=length, ds=length / len(P), raw_used=float(keep.mean()), bins=int(sel.sum()),
                bins_empty=int((~sel).sum()), chain_gap=gap)
    return P, info


def _closed_spline(P):
    """Spline cubica chiusa d'interpolazione per i punti P (ordinati, senza ripetere il primo), parametro = corda."""
    Q = np.vstack((P, P[:1]))
    s = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(Q, axis=0).T))))
    return CubicSpline(s, Q, bc_type='periodic'), s


def _boundary(cones, P, step):
    """Bordo chiuso: coni ordinati lungo il riferimento P, spline chiusa d'interpolazione campionata ogni ~step."""
    # Ordine dei coni dalla proiezione sul riferimento (indice del nodo più vicino; a parità, distanza
    # lungo la tangente). L'ordine potrà arrivare già pronto dal database dei coni: in quel caso questo
    # ordinamento si salta e si passano i coni così come sono.
    _, j = cKDTree(P).query(cones)
    t = np.roll(P, -1, axis=0)[j] - P[j]
    along = np.einsum('ij,ij->i', cones - P[j], t)
    ordered = cones[np.lexsort((along, j))]
    cs, s = _closed_spline(ordered)
    u = np.linspace(0.0, s[-1], max(int(s[-1] / step), 10), endpoint=False)
    return cs(u), ordered


def _ray_hits(origins, dirs, poly, max_dist):
    """Primo incrocio (t > 0) di ogni raggio origin + t*dir con la polilinea chiusa poly.
    Ritorna t (nan se nessun incrocio entro max_dist) e la direzione del segmento colpito."""
    a = poly
    d = np.roll(poly, -1, axis=0) - poly
    tree = cKDTree(a)
    t_out = np.full(len(origins), np.nan)
    ang = np.full(len(origins), np.nan)
    for i, (o, r) in enumerate(zip(origins, dirs)):
        # solo i segmenti vicini al raggio: centri entro max_dist dall'origine
        k = np.array(tree.query_ball_point(o, max_dist), dtype=int)
        if not len(k):
            continue
        dk, ak = d[k], a[k]
        den = r[0] * dk[:, 1] - r[1] * dk[:, 0]
        ok = np.abs(den) > 1e-12
        w = ak - o
        t = np.where(ok, (w[:, 0] * dk[:, 1] - w[:, 1] * dk[:, 0]) / np.where(ok, den, 1), np.inf)
        u = np.where(ok, (w[:, 0] * r[1] - w[:, 1] * r[0]) / np.where(ok, den, 1), -1)
        hit = ok & (t > 0) & (u >= 0) & (u <= 1)
        if hit.any():
            m = np.argmin(np.where(hit, t, np.inf))
            t_out[i] = t[m]
            ang[i] = np.arctan2(dk[m, 1], dk[m, 0])
    return t_out, ang


def track_geometry(P, cones, step=0.1, max_width=10.0):
    """
    Bordi, normali, larghezze e direzioni nei nodi del riferimento P (spec, Pre-trattamento passi 1, 4, 5, 6).

    P:     (N, 2) riferimento chiuso nel verso di marcia (closed_centerline).
    cones: (K, 3) coni (x, y, colore). Blu = bordo sinistro, giallo = destro; gli arancioni vanno al lato
           su cui stanno rispetto a P (chiudono il buco della linea di partenza).

    Ritorna un dict di array per nodo:
      n (N, 2) normale unitaria a sinistra; psi direzione del riferimento; kappa curvatura del riferimento;
      w_left, w_right distanza lungo ±n fino alla linea dei coni (senza margini: li toglie il vincolo di pista);
      theta_left, theta_right direzione dei bordi nei punti d'incontro;
      normals_ok: raggio di curvatura > larghezza sul lato interno (spec, passo 6);
    più left, right: bordi campionati ogni ~step, e cones_left, cones_right: coni ordinati per lato.
    ValueError se da un nodo la normale non incontra un bordo entro max_width.
    """
    P = np.asarray(P, dtype=float)
    cones = np.asarray(cones, dtype=float).reshape(-1, 3)
    cs, s = _closed_spline(P)
    d1, d2 = cs(s[:-1], 1), cs(s[:-1], 2)
    speed = np.hypot(d1[:, 0], d1[:, 1])
    n = np.column_stack((-d1[:, 1], d1[:, 0])) / speed[:, None]
    psi = np.arctan2(d1[:, 1], d1[:, 0])
    kappa = (d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / speed ** 3

    xy, col = cones[:, :2], cones[:, 2]
    orange = np.isin(col, (ORANGE_BIG, ORANGE_SMALL))
    _, j = cKDTree(P).query(xy)
    on_left = np.einsum('ij,ij->i', xy - P[j], n[j]) > 0
    left, cones_left = _boundary(xy[(col == BLUE) | (orange & on_left)], P, step)
    right, cones_right = _boundary(xy[(col == YELLOW) | (orange & ~on_left)], P, step)

    w_left, theta_left = _ray_hits(P, n, left, max_width)
    w_right, theta_right = _ray_hits(P, -n, right, max_width)
    missing = np.flatnonzero(np.isnan(w_left) | np.isnan(w_right))
    if len(missing):
        raise ValueError(f"normale senza bordo entro {max_width} m in {len(missing)} nodi, primi: {missing[:10].tolist()}")

    inner = np.where(kappa > 0, w_left, w_right)
    normals_ok = np.abs(kappa) * inner < 1.0
    return dict(n=n, psi=psi, kappa=kappa, w_left=w_left, w_right=w_right, theta_left=theta_left,
                theta_right=theta_right, normals_ok=normals_ok, left=left, right=right,
                cones_left=cones_left, cones_right=cones_right)
