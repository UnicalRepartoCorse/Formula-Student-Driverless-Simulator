#!/usr/bin/env python3
"""
Prova di local e global planner in FSDS su tutte le piste di maps/layouts, una dopo l'altra.

Il simulatore resta aperto: a ogni pista si carica il nuovo csv in customMap (come i comandi da console
"ke Default__custom_map_loader SetCustomMapPath ..." e "open customMap", dati qui con CustomMaps/next_track.txt,
vedi maps/install_layouts.py). Per ogni pista: avvia bridge, centerline_node, global_node,
rrt_node e pure_pursuit; aspetta che l'auto completi --laps giri sulla raceline di global_node; chiude i nodi.
Se l'auto non completa un giro in --lap-timeout s viene riportata al via (come il backspace nel simulatore). Se
non segue ancora la raceline si riavviano anche i nodi: con quelli vecchi rrt_node tiene il path di prima del reset e
conta giri mai fatti. Una pista fallisce, e si passa alla successiva, dopo --max-resets reset, se un
processo termina, se la raceline non arriva entro --max-local-laps giri (sommati su tutti i tentativi) o se si supera --timeout.

uso (WSL, dalla cartella ros2/, senza altri nodi attivi; il simulatore chiuso, lo avvia lo script, o già su customMap):
  source install/setup.bash
  python3 src/driverless/testing/track_test.py                      tutte, tranne acceleration e skidpad
  python3 src/driverless/testing/track_test.py track_2 fsg19        solo queste
  opzioni: --laps 3  --lap-timeout 120  --max-resets 5  --timeout 1200 (s per pista)  --max-local-laps 6
           --max-progression-step 4.5 (centerline_node)  --out ~/driverless_logs
Ctrl-C chiude i nodi e lascia aperto il simulatore; i risultati delle piste già finite restano.

Scrive in <out>/track_test_<data>/: results.csv, da_rivedere.txt (piste fallite, o superate toccando
coni sulla raceline o lontano da essa) e, per ogni pista, l'uscita dei processi e i log dei planner.
Se il simulatore è chiuso reinstalla prima le piste (maps/install_layouts.py). Tiene sveglio il PC durante la prova.
"""
import argparse
import csv
import math
import os
import re
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path as FilePath

import numpy as np
import rclpy
from fs_msgs.msg import Cone, ExtraInfo, Track
from fs_msgs.srv import Reset
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float32

REPO = FilePath(__file__).resolve().parents[4]
SIM = REPO / 'simulator/fsds-v2.2.0-windows'
NEXT_TRACK = SIM / 'CustomMaps/next_track.txt'
PORT = 41451                     # fissa nel bridge
SKIP = {'acceleration_layout', 'skidpad_layout'}
CTE_REVIEW = 1.0         # m, errore dalla raceline oltre cui una pista superata va comunque rivista
NODES = ('centerline_node', 'global_node', 'rrt_node', 'pure_pursuit')
SYSTEM32 = '/mnt/c/Windows/System32/'
POWERSHELL = [SYSTEM32 + 'WindowsPowerShell/v1.0/powershell.exe', '-NoProfile', '-Command']
OFF_TRACK = 6.0       # m dal cono più vicino: auto considerata fuori pista
JUMP = 5.0            # m tra due odometrie: auto riportata al via
START_GATE = 3.0      # m, mezza larghezza del traguardo dei giri local (l'auto parte da 0, 0 verso +x)
FIELDS = ['track', 'ok', 'reason', 'local_laps', 'laps_seen_by_rrt', 'global_laps', 'lap_times', 'resets', 'off_track', 'cones_local', 'cones_global',
          'cte_mean', 'cte_max', 'duration']


class Failed(Exception):
    """La prova di questa pista è fallita: il testo è il motivo."""


class SimError(Exception):
    """Il simulatore non risponde: inutile provare le altre piste."""


class Monitor(Node):
    """Segue l'auto durante la prova di una pista."""

    def __init__(self):
        super().__init__('track_test')
        self.cones = None         # numero di coni (blu, gialli) pubblicati dal bridge
        self.cone_xy = None
        self.off_track = 0        # uscite di pista
        self.outside = False
        self.resets = 0
        self.last = None          # ultima posizione
        self.driven = 0.0         # m dall'ultimo passaggio al via
        self.lap_start = time.monotonic()  # ultimo giro finito, reset o passaggio alla raceline
        self.local_laps = 0       # contati qui al passaggio dal via
        self.rrt_laps = 0         # contati da rrt_node, che innesca global_node
        self.path = None          # (N, 2) raceline
        self.idx = None
        self.steps = 0            # punti di raceline percorsi
        self.lap_times = []       # s, giri sulla raceline
        self.hit, self.hit_local = 0, 0
        self.cte = []

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Track, '/fsds/testing_only/track', self.on_track, latched)
        self.create_subscription(Odometry, '/fsds/testing_only/odom', self.on_odom, 1)
        self.create_subscription(ExtraInfo, '/fsds/testing_only/extra_info', self.on_info, 1)
        self.create_subscription(Bool, '/planning/lap_completed', self.on_lap, latched)
        self.create_subscription(Path, '/planning/global_trajectory', self.on_path, 1)
        self.reset_client = self.create_client(Reset, '/fsds/reset')
        self.create_subscription(Float32, '/control/cross_track_error', self.on_cte, 10)

    def on_track(self, msg):
        colors = [c.color for c in msg.track]
        self.cone_xy = np.array([(c.location.x, c.location.y) for c in msg.track])
        self.cones = colors.count(Cone.BLUE), colors.count(Cone.YELLOW)

    def on_info(self, msg):
        self.hit = msg.doo_counter

    def on_lap(self, msg):
        if self.path is None:
            self.rrt_laps += 1

    def on_cte(self, msg):
        if self.path is not None:
            self.cte.append(abs(msg.data))

    def on_path(self, msg):
        if self.path is None:
            self.path = np.array([(p.pose.position.x, p.pose.position.y) for p in msg.poses[:-1]])
            self.lap_start = time.monotonic()
            self.hit_local = self.hit

    def on_odom(self, msg):
        now = time.monotonic()
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        jumped = self.last is not None and math.dist(self.last, (x, y)) > JUMP
        if self.cone_xy is not None:
            outside = bool(np.hypot(*(self.cone_xy - (x, y)).T).min() > OFF_TRACK)
            self.off_track += outside and not self.outside
            self.outside = outside
        last, self.last = self.last, (x, y)
        if jumped:                # il giro ricomincia dal via
            self.driven, self.steps, self.idx = 0.0, 0, None
            return
        if self.path is None:
            if last is not None:
                self.driven += math.dist(last, (x, y))
                if last[0] < 0.0 <= x and abs(y) < START_GATE and self.driven > 30.0:
                    self.local_laps += 1
                    self.driven = 0.0
                    self.lap_start = now
            return
        n = len(self.path)
        # Finestra attorno all'ultimo punto: dove la pista ripassa vicino a sé stessa non si salta di tratto.
        window = np.arange(n) if self.idx is None else np.arange(self.idx - 10, self.idx + 40) % n
        d = np.hypot(*(self.path[window] - (x, y)).T)
        best = int(window[d.argmin()])
        if self.idx is not None:
            self.steps += (best - self.idx + n // 2) % n - n // 2
        self.idx = best
        if self.steps >= n:
            self.steps -= n
            self.lap_times.append(now - self.lap_start)
            self.lap_start = now

    def reset_car(self):
        future = self.reset_client.call_async(Reset.Request(wait_on_last_task=False))
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if not future.done():
            raise Failed('il servizio /fsds/reset non risponde')
        self.resets += 1
        self.lap_start = time.monotonic()


def sim_running():
    out = subprocess.check_output([SYSTEM32 + 'tasklist.exe', '/FI', 'IMAGENAME eq Blocks.exe'], stdin=subprocess.DEVNULL)
    return b'Blocks.exe' in out


def start_sim(track):
    def win(path):
        return subprocess.check_output(['wslpath', '-w', str(path)], text=True).strip().replace("'", "''")
    args = f'FSOnline -windowed -ResX=1280 -ResY=720 -CustomMapPath=../../../CustomMaps/{track}.csv'
    subprocess.run(POWERSHELL + [f"Start-Process '{win(SIM / 'FSOnline/Binaries/Win64/Blocks.exe')}' "
                                 f"-ArgumentList '{args}' -WorkingDirectory '{win(SIM)}'"],
                   check=True, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL)


def load_track(track):
    """Carica la pista nel simulatore aperto (lo avvia se è chiuso) e aspetta la conferma nel suo log."""
    if not sim_running():
        start_sim(track)
    # Il simulatore ricarica solo se il percorso cambia: la cartella fittizia lo rende sempre diverso.
    path = f'../../../CustomMaps/{time.time_ns()}/../{track}.csv'
    NEXT_TRACK.write_text(path)
    end = time.monotonic() + 60
    while time.monotonic() < end:
        time.sleep(0.5)
        logs = [p for p in (SIM / 'FSOnline/Saved/Logs').glob('FSOnline*.log') if 'backup' not in p.name]
        for log in sorted(logs, key=lambda p: p.stat().st_mtime)[-1:]:
            if 'to LoadMap(/Game/customMap)' in log.read_text(errors='replace').partition(path)[2]:
                return
    raise SimError('il simulatore non carica la pista: chiudilo e rilancia lo script')


def keep_awake():
    """Senza, il PC inattivo si blocca e la prova resta sospesa. Finisce con lo script (chiusura di stdin)."""
    code = ("$k = Add-Type -PassThru -Name K -Namespace W -MemberDefinition "
            "'[DllImport(\"kernel32.dll\")] public static extern uint SetThreadExecutionState(uint f);'; "
            "[void]$k::SetThreadExecutionState([uint32]2147483651); [void][Console]::In.ReadToEnd()")
    return subprocess.Popen(POWERSHELL + [code], stdin=subprocess.PIPE, stdout=subprocess.DEVNULL)


def port_open(host):
    try:
        socket.create_connection((host, PORT), 1).close()
        return True
    except OSError:
        return False


def start(command, log):
    # Sessione propria: ros2 run e ros2 launch hanno figli, si chiude tutto il gruppo.
    with open(log, 'a') as f:       # in coda: i nodi possono ripartire sulla stessa pista
        return subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=f, stderr=subprocess.STDOUT,
                                start_new_session=True)


def stop(processes):
    for sig, wait in ((signal.SIGINT, 5), (signal.SIGKILL, 2)):
        for p in processes:
            try:
                os.killpg(p.pid, sig)
            except ProcessLookupError:
                pass
        end = time.monotonic() + wait
        for p in processes:
            try:
                p.wait(max(0.1, end - time.monotonic()))
            except subprocess.TimeoutExpired:
                pass


def expected_cones(track):
    tags = [line.split(',')[0] for line in (SIM / 'CustomMaps' / f'{track}.csv').read_text().splitlines()]
    return tags.count('blue'), tags.count('yellow')


def start_nodes(processes, args, out):
    for name in NODES:
        command = ['ros2', 'run', 'driverless', name]
        if name in ('global_node', 'rrt_node'):
            command += ['--ros-args', '-p', f'log_dir:={out}']
        if name == 'centerline_node':
            command += ['--ros-args', '-p', f'max_progression_step:={args.max_progression_step}']
        processes[name] = start(command, out / f'{name}.log')


def drive(track, args, out, processes, monitor):
    """Avvia bridge e nodi e ritorna quando i giri sono completi; altrimenti solleva Failed."""
    start_time = time.monotonic()
    while not port_open(args.host):
        if time.monotonic() - start_time > 90:
            raise Failed('il simulatore non risponde')
        time.sleep(0.5)

    processes['bridge'] = start(['ros2', 'launch', 'fsds_ros2_bridge', 'fsds_ros2_bridge.launch.py',
                                 f'host:={args.host}'], out / 'bridge.log')
    ready = time.monotonic()
    while monitor.cones is None:
        rclpy.spin_once(monitor, timeout_sec=0.2)
        if processes['bridge'].poll() is not None or time.monotonic() - ready > 60:
            raise Failed('il bridge non pubblica i coni')
    if monitor.cones != expected_cones(track):
        raise Failed(f'coni blu e gialli {monitor.cones} invece di {expected_cones(track)}')

    start_nodes(processes, args, out)
    monitor.lap_start = start_time = time.monotonic()
    checked = 0.0
    while len(monitor.lap_times) < args.laps:
        rclpy.spin_once(monitor, timeout_sec=0.2)
        now = time.monotonic()
        if now - monitor.lap_start > args.lap_timeout:
            if monitor.resets >= args.max_resets:
                raise Failed(f'nessun giro completo in {args.lap_timeout:.0f} s dopo {monitor.resets} reset')
            print(f'    nessun giro completo in {args.lap_timeout:.0f} s: auto riportata al via '
                  f'({monitor.resets + 1}/{args.max_resets})', flush=True)
            restart = monitor.path is None
            if restart:
                stop([processes.pop(name) for name in NODES])
            monitor.reset_car()
            if restart:
                start_nodes(processes, args, out)
                monitor.lap_start = time.monotonic()
        if monitor.path is None and monitor.local_laps >= args.max_local_laps:
            errors = re.findall(r'Raceline non calcolata.*', (out / 'global_node.log').read_text())
            raise Failed(errors[-1] if errors else f'nessuna raceline dopo {monitor.local_laps} giri, '
                                                   f'rrt_node ne ha rilevati {monitor.rrt_laps}')
        if now - start_time > args.timeout:
            raise Failed(f'tempo massimo di {args.timeout:.0f} s superato')
        if now - checked > 1.0:
            checked = now
            for name, p in processes.items():
                if p.poll() is not None:
                    raise Failed(f'{name} terminato, vedi {name}.log')


def test_track(track, args, out):
    out.mkdir(parents=True)
    monitor, processes, reason = None, {}, ''
    begin = time.monotonic()
    try:
        load_track(track)
        monitor = Monitor()
        drive(track, args, out, processes, monitor)
    except Failed as ex:
        reason = str(ex)
    finally:
        stop(processes.values())
        if monitor is not None:
            monitor.destroy_node()
    has_path = monitor.path is not None
    return {
        'track': track, 'ok': not reason, 'reason': reason,
        'local_laps': monitor.local_laps, 'laps_seen_by_rrt': monitor.rrt_laps,
        'global_laps': len(monitor.lap_times),
        'lap_times': ' '.join(f'{t:.1f}' for t in monitor.lap_times),
        'resets': monitor.resets, 'off_track': monitor.off_track,
        'cones_local': monitor.hit_local if has_path else monitor.hit,
        'cones_global': monitor.hit - monitor.hit_local if has_path else '',
        'cte_mean': f'{np.mean(monitor.cte):.2f}' if monitor.cte else '',
        'cte_max': f'{np.max(monitor.cte):.2f}' if monitor.cte else '',
        'duration': f'{time.monotonic() - begin:.0f}',
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('tracks', nargs='*')
    parser.add_argument('--laps', type=int, default=3)
    parser.add_argument('--max-local-laps', type=int, default=6)
    parser.add_argument('--lap-timeout', type=float, default=120.0)
    parser.add_argument('--max-resets', type=int, default=5)
    parser.add_argument('--timeout', type=float, default=1200.0)
    parser.add_argument('--max-progression-step', type=float, default=4.5, help='m, parametro di centerline_node')
    parser.add_argument('--out', default='~/driverless_logs')
    parser.add_argument('--host', help='IP di Windows visto da WSL (default: gateway)')
    args = parser.parse_args()
    if args.host is None:
        args.host = re.search(r'default via (\S+)', subprocess.check_output(['ip', 'route'], text=True))[1]
    if not sim_running():       # aperto, tiene bloccata la patch
        subprocess.run([sys.executable, str(REPO / 'maps/install_layouts.py'), str(SIM)], check=True)

    available = sorted((p.stem for p in (SIM / 'CustomMaps').glob('*.csv')),
                       key=lambda n: [int(t) if t.isdigit() else t for t in re.split(r'(\d+)', n)])
    unknown = set(args.tracks) - set(available)
    if unknown:
        sys.exit(f"Piste sconosciute: {', '.join(sorted(unknown))}. Disponibili: {', '.join(available)}")
    tracks = args.tracks or [t for t in available if t not in SKIP]

    rclpy.init()
    probe = rclpy.create_node('track_test_probe')
    time.sleep(2.0)             # scoperta degli altri nodi
    others = probe.count_publishers('/fsds/control_command') + probe.count_publishers('/fsds/testing_only/odom')
    probe.destroy_node()
    if others:
        sys.exit('Bridge o pure_pursuit già attivi in un altro terminale: chiudili prima.')

    out = FilePath(args.out).expanduser() / time.strftime('track_test_%Y%m%d_%H%M%S')
    out.mkdir(parents=True)
    awake = keep_awake()
    passed = done = 0
    try:
        with open(out / 'results.csv', 'w', newline='') as f:
            writer = csv.DictWriter(f, FIELDS)
            writer.writeheader()
            f.flush()
            for i, track in enumerate(tracks, 1):
                print(f'[{i}/{len(tracks)}] {track} ...', flush=True)
                r = test_track(track, args, out / track)
                writer.writerow(r)
                f.flush()
                if r['ok'] and (r['cones_global'] or float(r['cte_max'] or 0) > CTE_REVIEW):
                    r['reason'] = f"superata, ma {r['cones_global']} coni toccati ed errore max {r['cte_max']} m sulla raceline"
                if r['reason']:
                    with open(out / 'da_rivedere.txt', 'a') as review:
                        review.write(f"{track}: {r['reason']} (reset {r['resets']}, uscite di pista {r['off_track']})\n")
                done += 1
                passed += r['ok']
                print(f"    {'OK' if r['ok'] else 'FALLITA: ' + r['reason']}  (giri local {r['local_laps']}, "
                      f"global {r['global_laps']} [{r['lap_times']}] s, reset {r['resets']}, uscite {r['off_track']}, coni {r['cones_local']}+{r['cones_global'] or 0}, "
                      f"errore laterale max {r['cte_max'] or '-'} m, {r['duration']} s)", flush=True)
    except KeyboardInterrupt:
        print('\nInterrotto.')
    except SimError as ex:
        print(f'Prova interrotta: {ex}')
    finally:
        NEXT_TRACK.unlink(missing_ok=True)
        awake.stdin.close()
        print(f'{passed} piste superate su {done} provate. Risultati: {out}/results.csv')
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
