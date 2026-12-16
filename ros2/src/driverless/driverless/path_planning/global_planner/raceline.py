"""
QP del global planner. Indipendente da ROS.

Spec (docs/Global_Path_Planner_architecture.md), sezioni "Variabili di decisione e geometria" e
"Funzione obiettivo". Incognite: α_i, spostamento del nodo p_i lungo la normale n_i, r_i = p_i + α_i n_i.
Spline cubica chiusa con parametro t in [0, 1] su ogni tratto: x'' = M x, x' = D1 x.
Curvatura linearizzata con le derivate prime del riferimento: κ ≈ κ_ref + E_κ α.
Obiettivo J = J_κ / J_κ⁰ + ε J_s / J_s⁰ = ½ αᵀ H α + fᵀ α + const.

Passi della roadmap: 3 matrici e obiettivo; 4 margine, limiti semplici su α e soluzione con quadprog;
5 iterazione con smorzamento e arresto (iterate).
Iterazione, ingombro con γ e vincolo di sterzo nei passi successivi.
I parametri fisici (vettura, coni, margini) arrivano dal chiamante: i valori stanno in global_planner.yaml.
"""
import numpy as np
import quadprog
from scipy.spatial import cKDTree
import time

from .preprocessing import BLUE, ORANGE_SMALL, YELLOW, resample_closed, track_geometry


def spline_matrices(n):
    """M e D1 della spline cubica chiusa per n nodi (spec: B ciclica 4/1, C ciclica −12/6, S scorrimento)."""
    I = np.eye(n)
    S = np.roll(I, 1, axis=1)  # (S x)_i = x_{i+1}
    M = np.linalg.solve(4 * I + S + S.T, -12 * I + 6 * (S + S.T))
    D1 = (S - I) - (I / 3 + S / 6) @ M
    return M, D1


def curvature_terms(P, normals, M, D1):
    """κ_ref e E_κ: curvatura del riferimento P e sua derivata rispetto ad α, a derivate prime fisse."""
    xp, yp = D1 @ P[:, 0], D1 @ P[:, 1]
    den = (xp ** 2 + yp ** 2) ** 1.5
    kref = (xp * (M @ P[:, 1]) - yp * (M @ P[:, 0])) / den
    # E_κ = Q_y M N_y − Q_x M N_x, con Q_x = diag(ȳ'/den), Q_y = diag(x̄'/den), N = diag(n)
    Ek = (xp / den)[:, None] * (M * normals[:, 1]) - (yp / den)[:, None] * (M * normals[:, 0])
    return kref, Ek


def objective(P, normals, eps=0.0, norm=None):
    """
    Obiettivo del QP nella forma ½ αᵀ H α + fᵀ α + const.

    P (N, 2) riferimento chiuso; normals (N, 2) normali unitarie a sinistra (le stesse di track_geometry,
    lungo cui sono misurate le larghezze); eps peso della distanza;
    norm = (J_κ⁰, J_s⁰): fissati alla prima iterazione e passati alle successive; None = calcolali su P.

    Ritorna dict: H, f, const, kref, Ek, Jk0, Js0, M, D1.
    """
    P = np.asarray(P, dtype=float)
    normals = np.asarray(normals, dtype=float)
    M, D1 = spline_matrices(len(P))
    kref, Ek = curvature_terms(P, normals, M, D1)

    # J_s: A = S − I differenza in avanti ciclica; A N_x = differenza in avanti delle colonne di diag(n_x)
    dx = np.roll(P[:, 0], -1) - P[:, 0]
    dy = np.roll(P[:, 1], -1) - P[:, 1]
    I = np.eye(len(P))
    A = np.roll(I, 1, axis=1) - I
    ANx, ANy = A * normals[:, 0], A * normals[:, 1]

    Jk0, Js0 = norm if norm is not None else (kref @ kref, dx @ dx + dy @ dy)
    H = 2 / Jk0 * Ek.T @ Ek + 2 * eps / Js0 * (ANx.T @ ANx + ANy.T @ ANy)
    f = 2 / Jk0 * Ek.T @ kref + 2 * eps / Js0 * (ANx.T @ dx + ANy.T @ dy)
    const = kref @ kref / Jk0 + eps * (dx @ dx + dy @ dy) / Js0
    return dict(H=(H + H.T) / 2, f=f, const=const, kref=kref, Ek=Ek, Jk0=Jk0, Js0=Js0, M=M, D1=D1)


def exact_curvature(R, M, D1):
    """Curvatura esatta nei nodi della spline cubica chiusa (parametro uniforme) per i punti R."""
    xp, yp = D1 @ R[:, 0], D1 @ R[:, 1]
    return (xp * (M @ R[:, 1]) - yp * (M @ R[:, 0])) / (xp ** 2 + yp ** 2) ** 1.5


def safety_margin(P, g, cones, half_small, half_big, d_map, d_track):
    """
    Margine per nodo w_s,i = r_c,i + d_map + d_track (spec, "Margine per nodo").

    r_c,i: metà base del cono più grande tra il più vicino a sinistra e il più vicino a destra del nodo P_i.
    g: uscita di track_geometry (coni per lato); cones: (K, 3) con il colore, per la dimensione della base.
    half_small: blu, gialli, arancioni piccoli; half_big: arancioni grandi e colori sconosciuti (prudenza).
    d_track: errore d'inseguimento, all'inizio uguale in tutti i nodi, poi da misurare nodo per nodo in FSDS.
    """
    cones = np.asarray(cones, dtype=float).reshape(-1, 3)
    half = np.where(np.isin(cones[:, 2], (BLUE, YELLOW, ORANGE_SMALL)), half_small, half_big)
    by_pos = cKDTree(cones[:, :2])
    rc = np.zeros(len(P))
    for side in (g['cones_left'], g['cones_right']):
        nearest = side[cKDTree(side).query(P)[1]]
        rc = np.maximum(rc, half[by_pos.query(nearest)[1]])
    return rc + d_map + d_track


def box_limits(g, b, w_s):
    """Limiti semplici su α (spec eq. di Heilmeier, ingombro senza γ): −w_R + b/2 + w_s ≤ α ≤ w_L − b/2 − w_s."""
    lo = -g['w_right'] + b / 2 + w_s
    up = g['w_left'] - b / 2 - w_s
    return lo, up


def solve_qp(H, f, lo, up):
    """
    min ½ αᵀ H α + fᵀ α con lo ≤ α ≤ up, risolto con quadprog (minimizza ½ xᵀGx − aᵀx con Cᵀx ≥ b).
    ValueError se un nodo ha lo > up (nessuno spazio) o se quadprog fallisce.
    """
    bad = np.flatnonzero(lo > up)
    if len(bad):
        raise ValueError(f"limiti impossibili (lo > up) in {len(bad)} nodi, primi: {bad[:10].tolist()}")
    I = np.eye(len(f))
    return quadprog.solve_qp(H, -f, np.hstack((I, -I)), np.concatenate((lo, -up)), 0)[0]


def iterate(P0, cones, car_width, half_small, half_big, d_map, d_track, ds, eps=0.0, damping=(1 / 3, 2 / 3),
            stop_dkappa=0.005, max_iterations=10, step=0.1, max_width=10.0):
    """
    Ciclo interno della spec (sezione "Iterazione"), con i limiti semplici del passo 4.

    Iterazione k: geometria e margini sul riferimento P (k = 1: P0, la centerline), obiettivo con J⁰ fissati
    alla prima iterazione, QP, passo smorzato α̃ = c_k α* (c = damping[k-1], poi 1), nuova linea
    R = P + α̃ n. Arresto: Δκ = max |κ linearizzata − κ esatta| sui nodi di R sotto stop_dkappa, controllato
    solo a passo intero (c = 1): con lo smorzamento il passo è piccolo e Δκ lo è per forza, anche lontano
    dalla soluzione. Poi R ricampionata a passo ds diventa il riferimento successivo (o l'uscita).

    Ritorna (P, history, converged): P linea finale a passo ~ds; history: un dict per iterazione.
    """
    P = np.asarray(P0, dtype=float)
    norm = None
    history = []
    for k in range(1, max_iterations + 1):
        t0 = time.perf_counter()
        g = track_geometry(P, cones, step, max_width)
        w_s = safety_margin(P, g, cones, half_small, half_big, d_map, d_track)
        lo, up = box_limits(g, car_width, w_s)
        o = objective(P, g['n'], eps, norm)
        norm = (o['Jk0'], o['Js0'])
        a = solve_qp(o['H'], o['f'], lo, up)
        c = damping[k - 1] if k <= len(damping) else 1.0
        at = c * a
        R = P + at[:, None] * g['n']
        k_lin = o['kref'] + o['Ek'] @ at
        k_ex = exact_curvature(R, o['M'], o['D1'])
        dk = float(np.abs(k_lin - k_ex).max())
        history.append(dict(k=k, c=c, n=len(P), dkappa=dk, J=float(0.5 * at @ o['H'] @ at + o['f'] @ at + o['const']),
                            sum_k2_exact=float(k_ex @ k_ex), kmax_exact=float(np.abs(k_ex).max()),
                            max_shift=float(np.abs(at).max()),
                            active=float(np.mean((np.abs(a - lo) < 1e-6) | (np.abs(a - up) < 1e-6))),
                            line=R, time=time.perf_counter() - t0))
        P = resample_closed(R, ds)
        if c == 1.0 and dk < stop_dkappa:
            return P, history, True
    return P, history, False
