# Formula Student Driverless Simulator (FSDS) - ROS 2 Jazzy Stack

Questo README contiene le istruzioni e tutti i comandi necessari per configurare, compilare e avviare la pipeline di controllo a guida autonoma su WSL (Ubuntu) interfacciata con il simulatore FSDS su Windows.

---

## 1. Compilazione del Workspace

Spostati nella cartella principale del workspace ROS 2 su WSL ed esegui la build di tutti i pacchetti (`driverless`, il bridge `fsds_ros2_bridge` e i messaggi `fs_msgs`).
> **Tip:** Usa `--symlink-install` in modo che qualsiasi modifica successiva ai file sorgente Python venga applicata immediatamente senza dover rieseguire la build.

```bash
# Entra nella cartella di lavoro
cd ros2

# Esegui il source di ROS 2 Jazzy
source /opt/ros/jazzy/setup.bash

# Compila tutti i pacchetti (driverless, fs_msgs, fsds_ros2_bridge)
colcon build --symlink-install

# Carica l'ambiente locale appena compilato
source install/setup.bash

# UNICO COMANDO 
cd ros2; source /opt/ros/jazzy/setup.bash; colcon build --symlink-install; source install/setup.bash

```

---

## 2. Avvio del Bridge del Simulatore (FSDS ROS 2 Bridge)

Il bridge collega il simulatore Unreal (in esecuzione su Windows) all'ambiente ROS 2 (su WSL). 

1. Assicurati che il simulatore FSDS sia aperto e avviato su Windows.
2. In un terminale di WSL, recupera automaticamente l'IP di Windows e avvia il bridge. Il launch legge `~/Formula-Student-Driverless-Simulator/settings.json` nella home WSL: deve essere un symlink alla radice del repo (`ln -sfn /mnt/c/PROJECT/Formula-Student-Driverless-Simulator-URC ~/Formula-Student-Driverless-Simulator`), altrimenti il launch fallisce con `FileNotFoundError`.

```bash
source /opt/ros/jazzy/setup.bash; cd ros2; source install/setup.bash

# Ottiene l'IP di Windows (host) da WSL
WINDOWS_IP=$(ip route | grep default | awk '{print $3}')

# Avvia il bridge interfacciato con Windows
ros2 launch fsds_ros2_bridge fsds_ros2_bridge.launch.py host:=$WINDOWS_IP
```

---

## 3. Avvio dei Nodi di Guida Autonoma

Apri tre terminali separati di WSL, esegui il source e lancia i nodi in quest'ordine:

### Terminale 1: Calcolo della Centerline
Calcola in tempo reale la centerline della pista dai coni visibili (entro 20 m, FOV 270°) e la pubblica su `/track/centerline`.
```bash
source /opt/ros/jazzy/setup.bash; cd ros2; source install/setup.bash

ros2 run driverless centerline_node
```

### Terminale 2: Pianificatore di percorso RRT*
Local planner RRT* cinematico: pianifica la traiettoria davanti all'auto e la pubblica su `/planning/trajectory`. Parametri e architettura nella sezione 5.
```bash
source /opt/ros/jazzy/setup.bash; cd ros2; source install/setup.bash

ros2 run driverless rrt_node
```

### Terminale 3: Regolatore Pure Pursuit
Segue `/planning/trajectory` e invia i comandi di accelerazione, freno e sterzata al simulatore FSDS. Serve solo a testare i planner, non è un controllore di produzione.

- Pure pursuit calcolato all'asse posteriore (odometria e path arretrati di `lr`), lookahead lungo il path `clip(0.4·v, 2, 5)` m, target oltre la fine del path lungo l'ultimo heading. Un path chiuso (ultimo punto sul primo, come quello del global planner) si segue giro dopo giro: ricerca, lookahead e limite di velocità proseguono oltre la giunzione.
- Velocità dalla curvatura del path: `min(v_max, √(a_lat/|κ|))` con anticipo di frenata (`v_max` 8.5 m/s, `a_lat` e `a_brake` 4 m/s²); freno se il path manca o è vecchio di più di `path_timeout` (2 s).
- Parametri ROS: `wheelbase`, `max_steering_angle`, `lr`, `lookahead_gain/min/max`, `v_max`, `v_min`, `a_lat`, `a_brake`, `kp_throttle`, `kp_brake`, `brake_deadband`, `path_timeout`, `path_topic` (`/track/centerline` per seguire la centerline), `rate`, `lap_topic`, `global_path_topic`.
- Solo per il testing: dopo la fine giro su `/planning/lap_completed`, al primo path su `/planning/global_trajectory` passa alla raceline e ignora `path_topic`; senza raceline resta sul local planner.
- Diagnostica: errore laterale su `/control/cross_track_error`, punto di lookahead su `/viz/lookahead`.
- Versione precedente, per confronto: `ros2 run driverless pure_pursuit_old`.
```bash
source /opt/ros/jazzy/setup.bash; cd ros2; source install/setup.bash

ros2 run driverless pure_pursuit
```

### Global planner (raceline dopo il giro 1)
Accumula la centerline durante il giro 1. Quando `rrt_node` segnala la fine del giro (`/planning/lap_completed`), calcola la raceline a curvatura minima con l'ingombro della vettura e il limite di sterzo. La pubblica come path chiuso su `/planning/global_trajectory`: punti dell'asse posteriore in `fsds/map`, ripubblicati a 2 Hz. Parametri in `driverless/path_planning/global_planner/global_planner.yaml`; spec in `driverless/path_planning/global_planner/docs/Global_Path_Planner_architecture.md`.

Dipendenza pip (non in apt): `python3 -m pip install --user --break-system-packages quadprog`.
```bash
source /opt/ros/jazzy/setup.bash; cd ros2; source install/setup.bash

ros2 run driverless global_node
# pure_pursuit passa da solo alla raceline appena è pronta, dopo la fine del giro 1 (logica di testing);
# per seguirla dall'avvio: ros2 run driverless pure_pursuit --ros-args -p path_topic:=/planning/global_trajectory
```

### Prova e analisi su più piste
`track_test.py` prova local e global planner su tutte le piste di `maps/layouts`, tranne acceleration e skidpad. Avvia da solo simulatore, bridge e nodi: chiudi prima quelli aperti a mano. Se il simulatore è già aperto deve essere su `customMap`. Per ogni pista aspetta 3 giri sulla raceline, poi carica la successiva. Se un giro supera i 120 s riporta l'auto al via; dopo 5 reset passa oltre.

```bash
source /opt/ros/jazzy/setup.bash; cd ros2; source install/setup.bash

python3 src/driverless/testing/track_test.py                  # tutte: 41 piste, circa 5 ore
python3 src/driverless/testing/track_test.py track_2 fsg19    # solo alcune
python3 src/driverless/testing/track_test.py --laps 4 --max-progression-step 5.5   # opzioni, elenco con --help

# Analisi delle piste superate: tempi local e global, coni, errore dalla raceline, tempi di calcolo
python3 src/driverless/testing/track_report.py                # ultima prova
python3 src/driverless/testing/track_report.py ~/driverless_logs/track_test_<data>_<ora>
```

Risultati in `~/driverless_logs/track_test_<data>_<ora>/`: `results.csv`, `da_rivedere.txt` (piste fallite, o superate con coni toccati o più di 1 m di errore sulla raceline) e i log di ogni pista. Ctrl-C ferma la prova e conserva le piste già finite.

---

## 4. Visualizzazione su RViz2

Per avviare RViz2 per il monitoraggio 3D (coni, traiettoria, albero di ricerca RRT*, centerline e modello 3D dell'auto):

```bash
source /opt/ros/jazzy/setup.bash
export GALLIUM_DRIVER=d3d12   # GPU in WSLg (meglio nel ~/.bashrc); senza, RViz disegna sulla CPU e ne usa ~2 core
rviz2
```

### Configurazione consigliata su RViz2:
* **Fixed Frame:** Impostalo scrivendo manualmente **`fsds/map`** (nella parte alta del pannello sinistro).
* **Views -> Target Frame:** Impostalo a **`fsds/FSCar`** (così la telecamera inseguirà automaticamente l'auto).
* **Views -> Type:** Impostalo a **`Orbit (rviz)`**.
* **Display Modello Auto (RobotModel):** Clicca su *Add -> By Display Type -> RobotModel*. Il modello 3D reale comparirà automaticamente ancorato alla vettura.
* **Display Traiettoria (Path):** Aggiungi un display cliccando su *Add -> By Topic -> /planning/trajectory (Path)*.
* **Display Marker (MarkerArray):**
  * Aggiungi `/planning/viz` per vedere l'albero di ricerca RRT* e i campioni (parametri `viz_tree`, `viz_samples`), la linea di traguardo locale e il path interno del planner (riferito all'asse posteriore, 0.745 m dietro `/planning/trajectory`, che è al CoG).
  * Aggiungi `/viz/cones` per vedere i cilindri colorati che rappresentano i coni blu/gialli.
  * Aggiungi `/debug/centerline` per verificare la mesh di Delaunay e la centerline di riferimento.

### Risoluzione problemi telecamera o pannelli buggati in RViz2:
Se la telecamera 3D smette di rispondere o se il pannello delle visualizzazioni (*Views*) si scollega diventando non cliccabile:
* **Per resettare il layout:** Vai nel menu in alto di RViz su **Panels** -> **Reset**.
* **Per forzare un avvio pulito privo di vecchie configurazioni:**
  ```bash
  rviz2 -d ""
  ```

---

## 5. Architettura del Local Planner RRT*

Descrizione completa (algoritmo, nodo, parametri, log, verifica, limiti): [`driverless/path_planning/local_planner/docs/rrt_architecture.md`](driverless/path_planning/local_planner/docs/rrt_architecture.md).

Codice in `driverless/path_planning/local_planner/`; `centerline_node.py` resta in `driverless/path_planning/` perché condiviso con il global path, e `driverless/utils/` contiene collision checker, log e funzioni sugli angoli.

In sintesi:

* **`rrt_star.py`** (Python puro, frame veicolo): RRT* cinematico ad **archi a curvatura costante**, soluzione esatta del bicycle model all'asse posteriore, con `|κ| ≤ tan(21.4°)/1.58 ≈ 0.248 1/m` (sterzo misurato in FSDS) e `|Δκ| ≤ σ·l` (σ 0.1). Campionamento guidato dalla centerline con goal bias, choose parent con soli collegamenti esatti, costo in secondi `l·(1/v(κ) + w·(κ/κmax)²)`. Il path finale è la catena esatta dell'albero accorciata da uno shortcut ad archi esatti, che arriva su una posa allineata alla pista scelta per costo. Nessuna spline o smoothing a valle.
* **`rrt_node.py`** (ROS 2, 10 Hz): ripianifica quando vede coni nuovi su entrambi i lati o quando il path davanti all'auto è più corto di 10 m; riparte dal path pubblicato a `replan_overlap` metri dalla fine, mai a meno di 3 m davanti all'auto, con la sua curvatura; accetta solo piani che raggiungono la goal line, preferendo quelli che arrivano sulla posa d'arrivo; senza centerline non pianifica. L'odometria FSDS è al CoG: il nodo la porta all'asse posteriore (`lr` = 0.745 m) e pubblica la traiettoria riportata al CoG.
* **Log diagnostico:** `~/driverless_logs/rrt_<data>_<ora>.jsonl` in WSL (parametro `log_dir`, `''` lo disattiva); con input, seed e parametri di ogni piano, che si ricostruisce offline in modo esatto.

### Parametri principali di `rrt_node`

| Parametro | Default | Descrizione |
| :--- | ---: | :--- |
| `step_size` | `0.7` | m, lunghezza massima di un arco di espansione |
| `max_iter` | `1000` | iterazioni per albero |
| `num_trees` | `2` | alberi per replan, vince il meno costoso |
| `sample_radius_centerline` | `1.4` | m, raggio di campionamento attorno alla centerline |
| `cone_radius` | `0.85` | m, distanza minima dal centro dei coni |
| `cone_range` | `20.0` | m, raggio dei coni considerati |
| `replan_overlap` | `7.0` | m, coda del path sostituita a ogni replan |
| `lr` | `0.745` | m, distanza CoG → asse posteriore |
| `max_kappa_rate` | `0.1` | σ [1/m²], dalla velocità di sterzo misurata in FSDS |

I default stanno in [`driverless/path_planning/local_planner/rrt_node.yaml`](driverless/path_planning/local_planner/rrt_node.yaml), letto all'avvio (modificarlo richiede `colcon build`; con `--symlink-install` no). Tabella completa in [`driverless/path_planning/local_planner/docs/rrt_architecture.md`](driverless/path_planning/local_planner/docs/rrt_architecture.md). Override da riga di comando: `ros2 run driverless rrt_node --ros-args -p step_size:=0.7 -p replan_overlap:=8.0`.
