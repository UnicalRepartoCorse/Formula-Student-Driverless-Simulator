# driverless_bringup: simulare lo stack in FSDS

Pacchetto con il launch file della simulazione (`launch/sim.launch.py`) e il nodo `fsds_sensor_adapter`, che sostituisce i nodi CAN quando i dati arrivano da FSDS. Lo stack si accende **a strati**: ogni strato aggiunge un pezzo e lo confronta con il ground truth di FSDS.

ROS 2 Jazzy, Ubuntu 24.04, FSDS con bridge ROS 2 (`fsds_ros2_bridge`).

## 1. Installazione (una volta)

1. Copia la cartella `driverless_bringup` in `src/` del workspace, accanto a `driverless`, `nodes`, `sensor_acquisition`, `cone_interfaces` e al bridge.
2. Applica le correzioni rimaste in `patches/`. Quelle di `nodes` (setup.py, database.py, image_stereo.py) sono già applicate nel pacchetto `nodes` che trovi accanto a questo.

| File | Dove va | Perché |
|---|---|---|
| `patches/driverless/setup.py` | `src/driverless/setup.py` | Installa `config/*.yaml` (senza, `rrt_node` e `global_node` non partono) e aggiunge l'eseguibile `global_node`. Controlla il percorso del modulo `global_node`. |
| `patches/fsds/settings.json` | `~/Formula-Student-Driverless-Simulator/settings.json` | Camere rinominate `cam1` → `left`, `cam2` → `right`: la percezione legge `/fsds/left/...` e `/fsds/right/...`. |

3. Controlla che `rrt_node.yaml` e `global_planner.yaml` stiano in `src/driverless/config/`.
4. Compila:
```bash
cd ~/Formula-Student-Driverless-Simulator/ros2
colcon build --symlink-install
source install/setup.bash
```
`robot_localization` e `image_proc` vengono da apt: `sudo apt install ros-jazzy-robot-localization ros-jazzy-image-proc`.

## 2. Avvio

**Terminale 1, simulatore:** avvia FSDS, scegli la pista e lascialo aperto.

**Terminale 2, stack:** un comando per strato.

| Strato | Comando | Cosa gira | Cosa verifichi |
|---|---|---|---|
| 1. Planning e controllo | `ros2 launch driverless_bringup sim.launch.py rviz:=true` | bridge, `visual`, `centerline_node`, `rrt_node`, `pure_pursuit`, tutto su coni e odometria veri | Centerline, RRT e controllore senza errori di sensori |
| 2a. Localizzazione in parallelo | `... localization:=true` | + adattatore, `wheel_odometry`, TF statiche, `ekf_local`, `ekf_global`, `navsat_transform`, `gps_path` | Planning ancora su ground truth; confronti gli EKF con la verità |
| 2b. Planning sull'EKF | `... odom_source:=ekf` | come 2a, ma centerline, RRT e Pure Pursuit usano `/odometry/global` (`odom_source:=ekf_local` per l'EKF locale) | Che l'auto completi il giro con la sola localizzazione |
| 3a. Percezione in parallelo | `... perception:=true` | + rettifica stereo, `image_stereo`, database coni; planner ancora sui coni veri | Mappa dei coni (`/mapping/cones`) contro quella vera |
| 3b. Planner sulla percezione | `... cones_source:=perception` | centerline, RRT (e global) leggono `/mapping/cones` | Che l'auto giri con i coni visti dalle camere |
| 4. Stack completo | `... cones_source:=perception odom_source:=ekf` | percezione, database, EKF, planning, controllo | Tutta la pipeline, come in pista |

La percezione porta i coni nel frame `fsds/map` con la TF `fsds/map` → `fsds/FSCar`. Quando la localizzazione è accesa, questa TF la pubblica `global_pose_tf` dal **global EKF** (`/odometry/global`, con il GPS): è la posa che il database usa per mettere i coni in mappa, come nell'architettura. Con `odom_source:=ekf` anche planning e controllo usano il global EKF: l'EKF locale sta nel frame `odom`, che deriva (misurato in FSDS: circa 65° di yaw dopo un giro), mentre i coni sono in mappa; con la posa locale i planner vedrebbero i coni ruotati. `odom_source:=ekf_local` usa comunque l'EKF locale, per confronto. La TF che il Pure Pursuit pubblica dalla sua odometria viene deviata su un topic inutilizzato, per non avere due TF dello stesso frame. Senza localizzazione la TF resta quella del Pure Pursuit sul ground truth.

`cone_pose:=ground_truth` forza la posa vera per i coni anche con l'EKF acceso (utile per separare gli errori di percezione da quelli di localizzazione); `cone_pose:=global` usa il global EKF anche senza `localization:=true`.

Il global EKF stima `base_link` (asse posteriore), mentre `fsds/FSCar` è l'origine dell'auto in FSDS. `global_pose_tf` sposta la posa in avanti di `base_link_to_fscar_x` (default 1.365 m: in FSDS il GPS è nell'origine dell'auto, ma `static_tf.launch.py` lo mette 1.365 m davanti a `base_link`). Verificalo confrontando la TF con il ground truth (vedi sotto).

Per le prime prove con la percezione abbassa la velocità: `ros2 param set /pure_pursuit_controller v_max 4` (intero, come è dichiarato nel nodo).

Altri argomenti: `global_planner:=true` (vedi limiti), `bridge:=false` se il bridge gira a parte, `stereo_venv:=<percorso site-packages>` per il venv di YOLO/OpenVINO.

Per fermare tutto: Ctrl+C nel terminale 2. Per un nuovo giro: reset dalla finestra di FSDS e rilancio.

## 3. Cosa controllare

Apri un terzo terminale (con `source install/setup.bash`).

**Sempre**
```bash
ros2 topic hz /fsds/testing_only/odom      # ~250 Hz: il bridge è collegato
ros2 topic hz /track/centerline            # ~10 Hz
ros2 topic hz /planning/trajectory
ros2 topic echo /fsds/control_command      # throttle, steering, brake
ros2 topic echo /control/cross_track_error # errore laterale del Pure Pursuit
```

**Strato 2**
```bash
ros2 topic hz /imu/data /gps/fix /wheel_rpm /wheel/odometry
ros2 topic hz /odometry/local /odometry/global /odometry/gps
ros2 run tf2_tools view_frames             # albero TF: fsds/map -> map -> odom -> base_link
```
Confronta in RViz `/odometry/local`, `/odometry/global` e `/fsds/testing_only/odom` (display Odometry), più `/gps/path`.

Posa usata per i coni (global EKF) contro quella vera, con l'auto ferma e poi in movimento:
```bash
ros2 run tf2_ros tf2_echo fsds/map fsds/FSCar
ros2 topic echo /fsds/testing_only/odom --field pose.pose.position
```
Le due posizioni devono coincidere entro qualche decina di centimetri. Se sono ruotate tra loro (l'auto va dritta e la stima va di lato), va corretto `yaw_offset` in `ekf.yaml`; se c'è uno scarto costante lungo l'asse dell'auto, va corretto `base_link_to_fscar_x`.

**Strati 3 e 4**
```bash
ros2 topic hz /fsds/left/image_rect /stereo/cone_coords /mapping/cones
ros2 topic echo /mapping/cones --once      # coni in mappa, con colore
```
In RViz: `/stereo/rviz_cones` (rilevazioni del frame), `/track_markers` (coni veri, trasparenti) per vedere la differenza; immagini `/stereo/predicted_image` e `/stereo/disparity_image`. Se un cono vero non compare mai in `/mapping/cones`, il problema è nel rilevamento (immagine), se compare spostato è nella stereo o nella TF.

**RViz**: con `rviz:=true` si apre già configurato (`rviz/sim.rviz`): Fixed Frame `fsds/map`, vista dall'alto che segue l'auto; le odometrie (vera, EKF locale e globale) ci sono ma spente, si accendono con la spunta. Per configurarlo a mano: Fixed Frame `fsds/map`. Display utili: MarkerArray `/track_markers`, `/viz/cones`, `/debug/centerline`, il `viz_topic` di `rrt_node`; Path `/track/centerline` e `/planning/trajectory`; Marker `/viz/lookahead` e `/viz/car_model`. Salva la configurazione (File → Save Config) per non rifarla ogni volta.

## 4. Registrare le prove

```bash
ros2 bag record -o prova_$(date +%H%M) \
  /fsds/testing_only/odom /fsds/testing_only/track /fsds/control_command \
  /track/centerline /planning/trajectory /control/cross_track_error \
  /imu/data /gps/fix /wheel_rpm /wheel/odometry /odometry/local /odometry/global /odometry/gps \
  /tf /tf_static
```
Per la percezione aggiungi `/fsds/left/image_rect /fsds/right/image_rect /stereo/cone_coords`, ma il bag diventa grande.

## Sensori e tempo in FSDS (misurati su un giro registrato)

Le correzioni di questa sezione valgono solo in simulazione; codice, `ekf.yaml` e `static_tf.launch.py` della vettura restano invariati. Sono state misurate su un giro registrato con `ros2 bag record` e analizzato offline (`calibrazione_fsds/`, script e risultati).

**Tempo.** FSDS su Windows gira a circa 10 fps, ma ogni frame fa avanzare la fisica sempre di 1/30 s, mentre i timestamp avanzano della durata reale del frame (60-150 ms). Il bridge ripubblica ogni campione circa 20 volte e i messaggi arrivano a raffiche (fino a circa 0.6 s tra timestamp e arrivo). Tutti i nodi tranne il bridge usano `/clock` del bridge (`use_sim_time: true`); l'adattatore non pubblica un secondo `/clock` (`publish_clock:=false`): con due publisher l'orologio salta ("Detected jump back in time"). Gli EKF hanno `smooth_lagged_data: true` e `history_length: 2.0` per fondere misure arrivate in ritardo e `predict_to_current_time: true` (argomento `ekf_predict:=`) per pubblicare la posa all'istante attuale.

**Velocità e yaw rate.** Le velocità di FSDS (GSS, twist del ground truth) sono nel tempo della fisica: rispetto ai timestamp risultano circa 3 volte troppo alte, con un fattore che cambia con gli fps (2.9 nel giro registrato, 3.6 in un'altra prova). Lo yaw rate dell'IMU è in un'altra scala ancora (1.04-1.13). Nessun fattore fisso li corregge. `fsds_sensor_adapter` ricava quindi velocità ruote e yaw rate dalla posa vera, sullo spostamento tra il frame attuale e quello di 3 frame prima, con il timestamp all'inizio della finestra (l'EKF tiene la misura costante fino alla successiva e integra esattamente lo spostamento), più rumore gaussiano (`speed_noise`, `yaw_rate_noise`). Con un EKF simulato sul giro registrato: errore laterale 0.08 m rms (max 0.19), in avanti 0.07 m, yaw 1.8° rms. I circa 2° di yaw che restano sono lo slittamento in curva: l'odometria ruote, come sulla vettura, non misura la velocità laterale, quindi l'EKF non distingue la direzione in cui l'auto punta da quella in cui si muove. In pista sarà lo stesso. `sensor_source:=fsds` usa invece GSS e IMU di FSDS con `gss_scale` e `imu_yaw_scale`.

**GPS.** Il GPS di FSDS coincide con la posa vera allo stesso timestamp (errore 0.00 m): nessun offset, nessun ritardo. Il GPS è nell'origine dell'auto, quindi in simulazione `base_link` coincide con l'origine dell'auto: `gps_link` a (0, 0) (`gps_x`, `gps_y`) e `base_link_to_fscar_x:=0`. Con il braccio di leva di 1.365 m di `static_tf.launch.py`, `navsat_transform` (con `yaw_offset` di 90°) lo applicava ruotato e la posa risultava circa 1.4 m di lato.

**Orientamento del GPS.** `navsat_transform` usa lo yaw dell'EKF come bussola (`use_odometry_yaw: true`); misurato: con `yaw_offset` 0 l'uscita di navsat è la posa vera ruotata di -90°, quindi in simulazione `yaw_offset:=1.5708` (default). Inoltre `use_local_cartesian: true` (argomento `navsat_local_cartesian:=`): piano locale invece della griglia UTM, ruotata rispetto al nord vero di qualche decimo di grado.

**Varianza del GPS.** `gps_variance:=` (default 2.5, come `gps_can_node`): con i sensori coerenti il valore della vettura va bene (offline 2.5 meglio di 10).

**Pure Pursuit e velocità.** Allo strato 1 il Pure Pursuit legge la twist del ground truth, circa 3 volte la velocità vera: crede di andare più veloce di quanto va, con lookahead e limiti in curva calcolati su quella velocità. Con `odom_source:=ekf` legge la velocità vera: a parità di `v_max` va circa 3 volte più veloce e con un lookahead più corto. Per confrontare i due strati alla stessa velocità reale: `v_max:=3 a_lat:=1.5 lookahead_gain:=1.4 lookahead_min:=4.0` (sovrascrivono i parametri del nodo senza toccare il codice). La taratura del Pure Pursuit fatta allo strato 1 non vale per la vettura: va rifatta con la velocità vera.

**Punto di riferimento.** `rrt_node` e `pure_pursuit` assumono l'odometria nel baricentro e arretrano di `lr`; con `odom_source:=ekf` ricevono `/odometry/global_fscar` (il global EKF spostato sull'origine dell'auto da `global_pose_tf`, oggi con spostamento 0). Sulla vettura va scelta una convenzione unica (baricentro o asse posteriore) per EKF, RRT e Pure Pursuit.

**Vettura vera.** Da verificare anche lì: posizione dell'antenna GPS e suo ritardo, `use_local_cartesian: true`, `predict_to_current_time: true`, orientamento iniziale (con `use_odometry_yaw` e senza magnetometro o doppia antenna l'orientamento di partenza va fornito in altro modo).

## 5. Limiti attuali (da sistemare nello stack, non nel launch)

1. **Database con `test=True`.** Gli `assert` fermano il nodo quando due rilevazioni cadono entro 2 m dallo stesso cono (o viceversa): con la percezione vera può succedere. Se il nodo si ferma con `AssertionError`, avvialo con `ConeDB(test=False)` in `main` oppure rivedi l'associazione. Allo stesso modo non c'è un filtro di distanza: una disparità nulla produce coni lontanissimi che entrano nella mappa.
1. **Classe "unknown_cone".** In `image_stereo.py`, `color_mapping` non ha la classe 3: un cono sconosciuto fa perdere l'intero frame (KeyError dentro il try). Per correggerlo basta aggiungere `3: 4` (UNKNOWN in `fs_msgs/Cone`).
1. **Conteggio dei coni nuovi nell'RRT.** `rrt_node` riconosce i coni dalla posizione arrotondata a 10 cm. Con i coni veri le posizioni sono fisse, mentre quelle del database si spostano un po' a ogni media: lo stesso cono può contare come nuovo più volte (più ripianificazioni) e il ri-incontro dei coni di partenza può non scattare. Se succede, usa nel database un id stabile per cono, oppure arrotonda più largo.
2. **Fine giro non pubblicata.** `global_node` e il Pure Pursuit aspettano `/planning/lap_completed` (std_msgs/Bool) da `rrt_node`, ma il `rrt_node.py` attuale rileva il giro senza pubblicarlo. Senza quel segnale la raceline non viene mai calcolata e il Pure Pursuit resta sul path dell'RRT.
3. **Baricentro e asse posteriore con l'EKF.** `rrt_node` e `pure_pursuit` assumono che l'odometria sia al baricentro e arretrano di `lr` (0.745 m). FSDS dà il baricentro, mentre l'EKF stima `base_link`, che in `static_tf.launch.py` è il centro dell'asse posteriore. Con `odom_source:=ekf` l'arretramento viene fatto due volte. Va scelta una convenzione unica.
4. **Orientamento del GPS.** Con `use_odometry_yaw: true`, `navsat_transform` assume che lo yaw iniziale 0 punti a est. In FSDS l'auto parte verso nord, quindi `/odometry/gps` può risultare ruotato di 90° rispetto al ground truth. Se succede, in simulazione imposta `yaw_offset: 1.5708` in `ekf.yaml`.
5. **Altezza delle camere.** In `settings.json` le camere hanno `Z: 0.8`; in AirSim l'asse Z punta in basso, quindi una camera sopra l'auto dovrebbe avere Z negativa. Verificalo dall'immagine.
6. **Campo visivo.** Le camere hanno 90° di FOV e la percezione vede solo davanti: all'avvio centerline e RRT hanno pochi coni, e nei tornanti stretti i coni interni possono uscire dall'inquadratura. È lo stesso limite della ZED sulla vettura.
7. **`image_proc.launch.py`** pubblica una TF statica identità `fsds/map` → `fsds/FSCar`, in conflitto con quella dinamica del Pure Pursuit. `sim.launch.py` non la avvia: non lanciare i due insieme.
8. **Percorsi assoluti.** Il modello YOLO e il venv puntano a `/home/lenovo/...`: su un altro PC vanno cambiati (`stereo_venv` e `model_path` in `image_stereo.py`).
9. **Pure Pursuit.** Il launch usa l'eseguibile `pure_pursuit` (`driverless.controller.pure_pursuit`): deve essere la versione "per il testing dei planner", quella con parametri e passaggio alla raceline.
