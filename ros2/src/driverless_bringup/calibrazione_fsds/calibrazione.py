"""Calibrazione dei sensori di FSDS su un giro registrato, offline e senza ROS.

Registrazione (strato 1, un giro completo):
  ros2 bag record -o ~/calib_giro /fsds/imu /fsds/gps /fsds/gss /fsds/testing_only/odom /clock
Uso:
  python3 calibrazione.py ~/calib_giro/calib_giro_0.mcap

Stampa: tempo dei frame, fattori di scala di velocita' e yaw rate rispetto al moto vero, errore del GPS
rispetto alla posa vera, e un EKF 2D simulato (stesse varianze di ekf.yaml) con i sensori ricavati
dalla posa vera (come fsds_sensor_adapter) e con quelli di FSDS."""
import math
import random
import sys

import numpy as np

from bagread import load


def uniq(a):
    _, i = np.unique(a[:, 1], return_index=True)
    return a[np.sort(i)]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def ekf(od, gps_xy, meas_v, meas_w, gps_var):
    ev = [(t, 'v', z) for t, z in meas_v] + [(t, 'w', z) for t, z in meas_w] + [(t, 'g', xy) for t, xy in gps_xy]
    ev.sort(key=lambda e: e[0])
    X = np.array([od[0, 2], od[0, 3], od[0, 4], 0.0, 0.0]); P = np.diag([1, 1, 0.1, 1, 0.1]); t = od[0, 1]
    Q = np.diag([0.05, 0.05, 0.002, 2.0, 0.5]); out = []
    for te, kind, z in ev:
        dt = te - t
        if dt > 0:
            x, y, th, v, w = X
            X = np.array([x + v * math.cos(th) * dt, y + v * math.sin(th) * dt, th + w * dt, v, w])
            F = np.eye(5); F[0, 2] = -v * math.sin(th) * dt; F[0, 3] = math.cos(th) * dt
            F[1, 2] = v * math.cos(th) * dt; F[1, 3] = math.sin(th) * dt; F[2, 4] = dt
            P = F @ P @ F.T + Q * dt; t = te
        if kind == 'v':
            H = np.array([[0, 0, 0, 1, 0.]]); Rm = np.array([[0.01]]); zz = np.array([z])
        elif kind == 'w':
            H = np.array([[0, 0, 0, 0, 1.]]); Rm = np.array([[0.00025]]); zz = np.array([z])
        else:
            H = np.array([[1, 0, 0, 0, 0.], [0, 1, 0, 0, 0.]]); Rm = np.eye(2) * gps_var; zz = np.array(z)
        S = H @ P @ H.T + Rm; K = P @ H.T @ np.linalg.inv(S); X = X + K @ (zz - H @ X); P = (np.eye(5) - K @ H) @ P
        out.append((t, X[0], X[1], X[2]))
    out = np.array(out)
    xi = np.interp(out[:, 0], od[:, 1], od[:, 2]); yi = np.interp(out[:, 0], od[:, 1], od[:, 3])
    yt = np.interp(out[:, 0], od[:, 1], np.unwrap(od[:, 4]))
    ex, ey = out[:, 1] - xi, out[:, 2] - yi
    lat = -ex * np.sin(yt) + ey * np.cos(yt); lon = ex * np.cos(yt) + ey * np.sin(yt)
    dyaw = np.degrees(np.arctan2(np.sin(out[:, 3] - yt), np.cos(out[:, 3] - yt)))
    s = out[:, 0] > out[0, 0] + 5
    return (np.sqrt(np.mean(lat[s] ** 2)), np.abs(lat[s]).max(), np.sqrt(np.mean(lon[s] ** 2)),
            np.sqrt(np.mean(dyaw[s] ** 2)), np.abs(dyaw[s]).max())


def main(path):
    r = load(path)
    od, imu, gss, gps = r['odom'], uniq(r['imu']), uniq(r['gss']), uniq(r['gps'])
    t = od[:, 1]; d = np.diff(t); x, y, yw = od[:, 2], od[:, 3], np.unwrap(od[:, 4])
    print(f"Giro: {t[-1] - t[0]:.1f} s, {np.sum(np.hypot(np.diff(x), np.diff(y))):.1f} m")
    print(f"IMU: {len(r['imu'])} messaggi, {len(imu)} campioni distinti (ripetizioni del bridge)")
    print(f"Durata dei frame (ms): 5% {np.percentile(d, 5)*1e3:.0f}, mediana {np.median(d)*1e3:.0f}, 95% {np.percentile(d, 95)*1e3:.0f}")
    print(f"Ritardo d'arrivo (stamp - ricezione): std {np.std(od[:, 1] - od[:, 0])*1e3:.0f} ms")
    step = np.hypot(np.diff(x), np.diff(y)); v_tw = np.hypot(od[:, 5], od[:, 6]); ok = step > 0.1
    print(f"Spostamento per frame / (v twist * 1/30 s): mediana {np.median(step[ok] / (v_tw[1:][ok] / 30)):.3f}"
          "  (1.000 = la fisica avanza 1/30 s per frame)")
    dist_gss = np.sum(np.hypot(gss[1:, 2], gss[1:, 3]) * np.diff(gss[:, 1]))
    print(f"Velocita' GSS / vera (distanze integrate): {dist_gss / np.sum(step):.3f}")
    tot_imu = np.sum(imu[1:, 4] * np.diff(imu[:, 1]))
    print(f"Yaw rate IMU / vero (rotazioni integrate): {tot_imu / (yw[-1] - yw[0]):.3f}")
    R = 6378137.0; lat0, lon0 = math.radians(gps[0, 2]), math.radians(gps[0, 3])
    gx = (np.radians(gps[:, 3]) - lon0) * math.cos(lat0) * R; gy = (np.radians(gps[:, 2]) - lat0) * R
    gx = gx - gx[0] + np.interp(gps[0, 1], t, x); gy = gy - gy[0] + np.interp(gps[0, 1], t, y)
    xi = np.interp(gps[:, 1], t, x); yi = np.interp(gps[:, 1], t, y); ywi = np.interp(gps[:, 1], t, yw)
    ex, ey = gx - xi, gy - yi
    print(f"GPS - posa vera allo stesso timestamp: avanti {np.median(ex*np.cos(ywi)+ey*np.sin(ywi)):+.2f} m, "
          f"laterale {np.median(-ex*np.sin(ywi)+ey*np.cos(ywi)):+.2f} m, std {np.std(np.hypot(ex, ey)):.2f} m")
    gps_xy = list(zip(gps[:, 1], zip(gx, gy)))
    random.seed(0)
    for N in (1, 3):
        mv, mw = [], []
        for k in range(N, len(od)):
            a, b = od[k - N], od[k]; dt = b[1] - a[1]; dyaw = wrap(b[4] - a[4]); h = a[4] + 0.5 * dyaw
            tm = a[1]  # inizio dell'intervallo, come fsds_sensor_adapter
            mv.append((tm, ((b[2] - a[2]) * math.cos(h) + (b[3] - a[3]) * math.sin(h)) / dt + random.gauss(0, 0.05)))
            mw.append((tm, dyaw / dt + random.gauss(0, 0.005)))
        print("EKF, sensori dalla posa vera (N=%d frame, timestamp all inizio): laterale rms %.2f m (max %.2f), avanti rms %.2f m, yaw rms %.1f deg (max %.1f)"
              % ((N,) + ekf(od, gps_xy, mv, mw, 2.5)))
    fv = [(tt, math.hypot(a, b)) for tt, a, b in zip(gss[:, 1], gss[:, 2], gss[:, 3])]
    fw = [(tt, w) for tt, w in zip(imu[:, 1], imu[:, 4])]
    print("EKF, sensori FSDS grezzi:                 laterale rms %.2f m (max %.2f), avanti rms %.2f m, yaw rms %.1f deg (max %.1f)"
          % ekf(od, gps_xy, fv, fw, 2.5))


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'calib_giro/calib_giro_0.mcap')
