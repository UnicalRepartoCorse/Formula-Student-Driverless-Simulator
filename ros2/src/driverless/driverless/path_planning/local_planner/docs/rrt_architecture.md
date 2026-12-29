# Local planner RRT*: architettura

Riferimento tecnico del local planner del pacchetto `driverless` (branch `feat/planning`). Descrive il codice di `driverless/path_planning/local_planner/rrt_star.py` e `rrt_node.py` al 2026-11-28; i valori citati sono quelli di `rrt_node.yaml`. In caso di conflitto vale il codice. Stato di sviluppo e decisioni: `driverless/path_planning/local_planner/docs/agent/progress.md`.

Il global path ottimo è un tema separato e non è descritto qui.

## Ruolo

Il local planner calcola la traiettoria sul primo giro, su pista non ancora mappata, e serve da ripiego per rientrare sul path ottimo dopo un errore. Pianifica a ogni replan un tratto di circa 20 m davanti all'auto, entro l'orizzonte dei coni, e lo attacca al path già pubblicato.

```
/fsds/testing_only/track + odom ─> centerline_node ─ /track/centerline ─> rrt_node
/fsds/testing_only/track + odom ─────────────────────────────────────────> rrt_node
rrt_node ─ /planning/trajectory ─> pure_pursuit ─ /fsds/control_command ─> bridge
```

Due strati:

| File | Ruolo | Dipendenze |
| :--- | :--- | :--- |
| `path_planning/local_planner/rrt_star.py` | Algoritmo (`RRTStar`), frame veicolo | numpy, scipy (`cKDTree`), nessun ROS |
| `utils/collision_checker.py` | Collisione con i coni (`CollisionChecker`) | numpy, scipy |
| `path_planning/local_planner/rrt_node.py` | Nodo ROS: input, trigger, ripartenza, stitching, pubblicazione | rclpy |
| `utils/plan_logger.py` | Log diagnostico JSON Lines | nessun ROS |

## Modello del veicolo

- Bicycle model cinematico riferito all'**asse posteriore**. Stato `(x, y, θ, κ)`, con θ yaw del veicolo e κ curvatura.
- Primitiva: **arco a curvatura costante**, soluzione esatta del modello a sterzo costante. Nessuna approssimazione a punti e nessuno smoothing a valle.
- Vincoli su ogni arco di lunghezza `l`:
  - `|κ| ≤ κmax = tan(δmax)/L = tan(21.4°)/1.58 ≈ 0.248 1/m` (δmax equivalente a bicicletta misurato in FSDS il 2026-11-26; 24° è l'auto reale URC);
  - `|κ − κ_precedente| ≤ σ·l`, con σ = `max_kappa_rate` = 0.1 1/m² e l la lunghezza dell'arco nuovo. Dalla velocità di sterzo misurata (0.95 rad/s verso l'esterno) σ = 0.95/(1.58·v): 0.12 a 5 m/s, 0.071 a 8.5 m/s; 0.1 vale per circa 6 m/s. Limite noto: gli archi lunghi dello shortcut ammettono salti di κ grandi alla giunzione (fino a 0.32 con σ 0.1, log 2026-11-26 17:55), perché σ·l cresce con l. Un tetto sulla lunghezza è stato provato e annullato (lo shortcut ripiegava sulla catena dell'albero, più ondulata); sviluppo possibile: transizione graduale nello shortcut.
- Validità: il modello cinematico regge fino a circa 4 m/s² di accelerazione laterale (misura sui log del 2026-11-05: oltre, lo slittamento del posteriore lo rompe).

### Punto di riferimento

`/fsds/testing_only/odom` dà la posa del **CoG** di `fsds/FSCar` (documentazione FSDS). Il CoG sta `lr = 0.745 m` davanti all'asse posteriore (misurato dai log, vedi `progress.md`). `rrt_node` converte in entrambe le direzioni:

| Dove | Conversione |
| :--- | :--- |
| `odom_callback` | posa asse posteriore = posa CoG − `lr·(cosψ, sinψ)` |
| `publish_path` | punto pubblicato = stato asse posteriore + `lr·(cosθ, sinθ)`, yaw θ nell'orientazione |

Tutto il resto del nodo (frame veicolo, path interno, ripartenza, taglio, log, marker RViz) è all'asse posteriore. Con `lr:=0.0` il nodo torna al comportamento precedente.

## Algoritmo (`RRTStar.plan()`)

Lavora in frame veicolo: origine nel punto di riferimento dell'auto, x in avanti.

1. **Campionamento.**
   - Con probabilità `goal_bias` (0.1): punto 0.3-1.0 m oltre la goal line, in posizione laterale casuale. Serve perché lo steer non supera mai il campione e la centerline finisce sulla goal line: senza questi campioni il goal si raggiunge solo per caso.
   - Altrimenti: punto in un cerchio di raggio `sample_radius_centerline` (1.4 m) attorno a un punto casuale della centerline, escluso l'ultimo. Il campione è solo una posizione: l'heading del nuovo nodo lo impone l'arco. La centerline fa da supporto al campionamento, non da traiettoria.
   - Senza centerline il ramo uniforme chiama `CollisionChecker.xy_limit()`, che è vuota: errore (vedi Limiti).
2. **Steer.** Dal nodo più vicino, arco tangente al suo heading che passa per il campione, saturato a `|Δκ| ≤ σ·l` e `|κ| ≤ κmax`, lungo al massimo `step_size`. Campione dietro il nodo (`xl ≤ 0` nel suo frame): scartato, l'iterazione non aggiunge nodi (dal 2026-11-26; prima sterzo massimo verso il suo lato, ripristinabile con i commenti `SCARTO (1/2)` e `(2/2)` in `rrt_star.py`). In simulatore lo scarto porta gli alberi da ~970 a ~250 nodi e il piano da 260 a 61 ms di mediana, a parità di path. `node.path` sono i punti `(x, y, θ, κ)` ogni ≤ `path_resolution` (0.3 m) lungo l'arco, l'ultimo è il nodo; `node.segs` gli archi `(κ, l)` dal parent.
3. **Collisione.** `CollisionChecker.is_path_free` su tutti i punti dell'arco. Strategia `radial`: ogni punto deve stare a più di `cone_radius` (0.85 m) dal centro di ogni cono.
4. **Choose parent.** Tra i vicini entro `near_radius` (1.0 m; `None` = formula RRT* legata a `step_size`) si cerca l'arco esatto meno costoso che arriva sul nuovo nodo: un solo arco tangente al vicino, ammesso se va in avanti e rispetta κmax e Δκ. Il nuovo nodo è una foglia, quindi prende heading e κ dell'arco vincitore. Il collision check si fa solo sugli archi che migliorano il costo.
5. **Rewire** (`rewire`, spento). Implementato con soli collegamenti esatti: arco singolo verso una foglia, altrimenti biarc che conserva la posa del vicino e rispetta Δκ verso i suoi figli. Spento perché non supera la regola di `driverless/path_planning/local_planner/docs/agent/task.md` (costo −1/+0.5%, tempo +42-47%, goal non migliorati).
6. **Scelta del nodo finale.** Un nodo è al goal se ha superato la goal line di fianco al segmento (la proiezione cade tra i due estremi): oltre il prolungamento della linea si è fuori pista. Tra i nodi al goal, il meno costoso la cui catena dell'albero (dalla radice, esclusa) resta nel corridoio di `_in_corridor`, perché è il path restituito se lo shortcut fallisce. Se ci sono nodi al goal ma nessuno nel corridoio, `plan()` restituisce `None`. Se nessun nodo supera la goal line, restituisce il path verso il nodo più vicino, che `rrt_node` scarta.
7. **Estrazione e shortcut.** `_extract_path` concatena gli archi esatti della catena. Con `shortcut` (attivo in `rrt_node`, spento di default in `RRTStar`) la catena viene accorciata da `_shortcut`:
   - dalla posa corrente si collega con un solo arco il nodo più lontano raggiungibile; se nessun arco funziona, biarc verso la posa originale di un nodo;
   - con `goal_terminals`, la fine del path è la **posa d'arrivo** meno costosa su una trasversale 0.3 m oltre la fine della centerline, una ogni `terminal_spacing` (0.25 m) entro `sample_radius_centerline`, con l'heading della pista. Alla scelta si aggiunge `terminal_lateral_weight·(scostamento laterale)²` (0.3 s/m²), che tiene l'arrivo al centro: all'orizzonte la pista successiva non è nota;
   - `terminal_mode='end'`: la posa d'arrivo si prova solo quando un passo (arco o biarc) raggiunge l'ultimo nodo; se nessun biarc dalla posa corrente è libero, arco fino a un nodo intermedio e biarc da lì (`finish`: all'ingresso della S il biarc diretto toccava un cono). `'direct'` la prova da ogni posa;
   - se lo shortcut resta bloccato (da una posa con l'heading nuovo nessun arco né biarc è possibile), secondo tentativo **ancorato**: ogni passo finisce sulla posa originale di un nodo (biarc compatibile con l'arco successivo, oppure l'arco dell'albero verso il nodo successivo, preso così com'è), quindi un passo esiste sempre e nel caso peggiore il risultato coincide con la catena originale. Prima si restituiva la catena originale, ondulata e con κ fino a κmax;
   - con `corridor_check` ogni arco dello shortcut resta entro `sample_radius_centerline` + 0.1 m dalla centerline, così non esce tra due coni dello stesso lato (lo stesso controllo vale per la catena dell'albero, al punto 6). I punti prima dell'inizio della centerline, cioè dietro il suo primo punto e più vicini a quello che agli altri, non contano: alla partenza la centerline può iniziare 2.5 m davanti all'auto;
   - `shortcut_centerline` (spento) aggancia invece il path alla centerline quando è fattibile.

   Ogni arco dello shortcut rispetta κmax, Δκ e collisione. Il path restituito è una lista di `(x, y, θ, κ)` ogni ≤ `path_resolution`, con il costo; `RRTStar.on_terminal` dice se finisce su una posa d'arrivo. `_arc_connect` accetta |κ| fino a κmax + 1e-9: gli archi di `_steer` saturati a κmax, ricalcolati dalla corda, escono fino a 1e-14 oltre il limite e senza tolleranza il 55% veniva scartato (shortcut bloccato nel tornante, log 18:13).

### Costo

Per un arco di curvatura κ e lunghezza l, in secondi:

```
c(κ, l) = l · ( 1/v(κ) + w · (κ/κmax)² ),   v(κ) = min(v_max, √(μ·g/|κ|))
```

`v_max` 8.5 m/s, `mu` 1.0, `w_curvature` 0.05 s/m. La lunghezza non è un termine separato: è già nel tempo. Con `mu=1.0` il costo ammette fino a circa 9.8 m/s² laterali, oltre il limite di validità del modello cinematico.

## Nodo ROS (`rrt_node`)

### Topic

| Direzione | Topic | Tipo | Note |
| :--- | :--- | :--- | :--- |
| In | `/fsds/testing_only/track` (`cones_topic`) | `fs_msgs/Track` | mappa completa dei coni (ground truth), filtrata a `cone_range` |
| In | `/track/centerline` (`centerline_topic`) | `nav_msgs/Path` | da `centerline_node` |
| In | `/fsds/testing_only/odom` (`odom_topic`) | `nav_msgs/Odometry` | posa al CoG |
| In | `/fsds/control_command` (`control_command_topic`) | `fs_msgs/ControlCommand` | solo per il log, se `log_dir` non è vuoto |
| Out | `/planning/trajectory` (`trajectory_topic`) | `nav_msgs/Path` | `fsds/map`, punti al CoG, yaw nell'orientazione |
| Out | `/planning/lap_completed` (`lap_topic`) | `std_msgs/Bool` | `True` a ogni giro completato, `TRANSIENT_LOCAL`: innesco del global planner (`global_node`) |
| Out | `/planning/viz` (`viz_topic`) | `visualization_msgs/MarkerArray` | path (asse posteriore), goal line, coni; tutti gli alberi tentati nel replan (un id per albero, anche quelli senza goal) con `viz_tree`, i loro campioni con `viz_samples` |

### Ciclo a `plan_rate` (10 Hz)

1. Coni entro `cone_range` (20 m) dall'auto, in frame veicolo; aggiornamento del collision checker.
2. **Trigger del replan**, se vale almeno una delle condizioni:
   - nessun path ancora pubblicato;
   - almeno `new_cone_threshold` (1) coni nuovi su **entrambi** i lati dall'ultimo piano;
   - path pubblicato davanti all'auto più corto di `min_path_ahead` (10 m): in curva il lato interno può non mostrare coni nuovi per decine di metri.

   Senza replan il path viene tagliato e ripubblicato. Senza centerline (avvio) non si ripianifica: `RRTStar` campiona solo attorno alla centerline.
3. **Goal line:** trasversale di ±`goal_line_half_width` (2.0 m) nell'ultimo punto della centerline, normale all'ultimo segmento. Ripieghi: ultimi coni blu e giallo, poi il cono più lontano.
4. **Ripartenza** (`_compute_rrt_start`): sul path pubblicato, a `replan_overlap` (7.0 m) dalla fine, ma mai a meno di `min_restart_ahead` (3.0 m) davanti al punto del path più vicino all'auto. Dopo ogni piano fallito la distanza raddoppia, fino a 2^`max_restart_doublings` (16×). Se il path davanti è più corto, si riparte dalla sua fine; se l'auto l'ha superata (o il punto è dietro l'auto), dalla posa dell'auto e il path viene sostituito per intero (prima del 2026-11-19 la coda vecchia restava davanti al nuovo tratto: salto di 15.6 m nel log 16:35). La κ dello stato di ripartenza diventa `start_kappa`, così la giunzione rispetta Δκ come ogni arco. I coni **dietro** la posa di partenza ed entro `cone_radius` escono dal collision checker per quel piano (campo `ignored_cones` nel log): all'avvio l'asse posteriore sta a 0.66 m da un cono giallo alle spalle e nessun arco era libero (log 18:07, auto ferma). I coni davanti restano tutti.
5. **Piano:** `num_trees` (2) alberi con `max_iter` (1000) iterazioni, seed = numero progressivo del piano. Si accetta solo un albero che ha superato la goal line; tra questi vincono prima quelli che arrivano sulla posa d'arrivo, poi il meno costoso: un path che finisce su un nodo può costare meno solo perché finisce altrove. Il piano è sincrono nel callback del timer.
6. **Stitching:** taglio del tratto già percorso (`_trim_published_path`: tutto ciò che precede, lungo il path, il punto `trim_behind` (3.0 m) dietro il più vicino all'auto), rimozione della coda sostituita, aggiunta del nuovo tratto. `published_path_global` e `published_states` restano allineati.
7. Pubblicazione di `/planning/trajectory` (al CoG) e dei marker.

Fine giro: quando l'auto ripassa dalla posa di partenza (entro `lap_gate_half_width` di lato, nel verso di partenza) dopo almeno `lap_min_travel` metri, la memoria dei coni si azzera e il replan riparte; il nodo pubblica `True` su `lap_topic`.

### Parametri ROS

Default in `driverless/path_planning/local_planner/rrt_node.yaml` (unica fonte, letta da `rrt_node` all'avvio); `--ros-args -p` o `--params-file` li sovrascrivono. Il record `session` e ogni `plan` del log li registrano tutti.

| Parametro | Default | Significato |
| :--- | ---: | :--- |
| `collision_strategy` | `'radial'` | strategia del collision checker (`'boundaries'` presente, non usata) |
| `cone_radius` | 0.85 | m, distanza minima dal centro del cono al punto di riferimento |
| `cone_range` | 20.0 | m, raggio dei coni passati al planner; deve coprire la centerline |
| `max_steering_angle` | 21.4° | rad, sterzo massimo equivalente a bicicletta, misurato in FSDS il 2026-11-26 |
| `wheelbase` | 1.58 | m |
| `lr` | 0.745 | m, CoG → asse posteriore; 0 = nessuna conversione |
| `step_size` | 0.7 | m, lunghezza massima di un arco di steer |
| `sample_radius_centerline` | 1.4 | m |
| `max_iter` | 1000 | iterazioni per albero |
| `num_trees` | 2 | alberi per replan |
| `near_radius` | 1.0 | m; ≤ 0 = formula RRT* |
| `rewire` | False | |
| `max_kappa_rate` | 0.1 | σ, 1/m², dalla velocità di sterzo misurata |
| `v_max`, `mu`, `w_curvature` | 8.5, 1.0, 0.05 | costo |
| `path_resolution` | 0.3 | m tra due punti del path |
| `shortcut` | True | |
| `shortcut_centerline` | False | |
| `goal_terminals` | True | |
| `terminal_mode` | `'end'` | `'end'` o `'direct'` |
| `terminal_lateral_weight` | 0.3 | s/m² |
| `corridor_check` | True | |
| `goal_bias` | 0.1 | |
| `replan_overlap` | 7.0 | m |
| `min_path_ahead` | 10.0 | m |
| `min_restart_ahead` | 3.0 | m |
| `centerline_topic`, `cones_topic` | `/track/centerline`, `/fsds/testing_only/track` | |
| `log_dir` | `~/driverless_logs` | `''` disattiva il log |
| `log_tree` | False | registra anche nodi e campioni dell'albero scelto |
| `viz_tree` | True | pubblica su `/planning/viz` archi e nodi di tutti gli alberi tentati |
| `viz_samples` | True | pubblica su `/planning/viz` i punti campionati |
| `viz_lifetime` | 400 | s, durata dei marker in RViz |
| `new_cone_threshold` | 1 | coni nuovi su entrambi i lati che fanno ripianificare |
| `max_restart_doublings` | 4 | raddoppi massimi di `replan_overlap` dopo piani falliti |
| `trim_behind` | 3.0 | m di path pubblicato tenuti dietro l'auto |
| `goal_line_half_width` | 2.0 | m, metà larghezza della goal line |
| `plan_rate` | 10.0 | Hz del timer di planning, letto all'avvio |
| `lap_min_travel` | 30.0 | m percorsi prima che il passaggio dal via conti come giro |
| `lap_gate_half_width` | 3.0 | m, metà larghezza del traguardo |
| `odom_topic`, `control_command_topic`, `trajectory_topic`, `lap_topic`, `viz_topic` | vedi YAML | topic di odometria, comando (solo log), traiettoria, fine giro e RViz |

`RRTStar` ha default propri, in parte diversi (`max_iter` 500, `step_size` 1.0, `max_steering_angle` 0.4, `wheelbase` 1.5, `max_kappa_rate` 0.4, `path_resolution` 0.1, `v_max` 7.0, `terminal_lateral_weight` 1.0, `shortcut` False): il valutatore e i test li impostano esplicitamente.

## Log diagnostico

`PlanLogger` scrive `~/driverless_logs/rrt_<data>_<ora>.jsonl` (in WSL), un record per riga:

- `session`: tutti i parametri all'avvio;
- `plan`: ogni replan, con input in frame veicolo (start, `start_kappa`, goal line, centerline, coni), seed, alberi, path scelto, path pubblicato, ripartenza, posa dell'auto, tempo. Con gli stessi input e seed `RRTStar` ricostruisce il piano offline in modo esatto;
- `tick`: a `plan_rate` (10 Hz), posa (asse posteriore dal 2026-11-19, CoG nei log precedenti), velocità, ultimo comando.

## Limiti noti

- Senza centerline `RRTStar` va in `TypeError` (`xy_limit()` vuota); `rrt_node` non lo chiama senza centerline.
- La goal line dipende dagli ultimi due punti della centerline: se sono quasi paralleli alla pista la linea è storta.
- Scenario S del valutatore: goal 25/30 con `goal_bias` 0.2, sotto la soglia L2 (29/30); con σ 0.1 scende a 15/30 (piani della chicane rigiocati: 96/103, prima 103/103).
- σ = 0.1 è un valore unico per tutte le velocità: dalla misura vale circa a 6 m/s, è ottimista sopra (0.071 a 8.5 m/s) e prudente sotto.
- Tempo di replan circa 60 ms di mediana con 2 alberi e lo scarto (log 2026-11-26; 190-260 ms senza). L6 in pausa fino alla fine dello sviluppo. Il piano è sincrono: se un replan dura più di `min_restart_ahead / v` (circa 0.35 s a 8 m/s), l'auto può superare la fine del path pubblicato (ondulazione del log 2026-11-26 12:15, piani a 500-1166 ms per carico esterno: `pure_pursuit_old` mirava a un punto dietro; il `pure_pursuit` attuale prosegue lungo l'ultimo heading). Il carico esterno era RViz che disegnava sulla CPU (llvmpipe in WSLg); con `GALLIUM_DRIVER=d3d12` il log 2026-11-27 11:42 (22 min, 2195 piani) ha mediana 42 ms, p95 67, max 153.
- La percezione non c'è ancora: il planner legge la ground truth. Non va aggiunta logica che dipenda da coni perfetti o già ordinati.
- La strategia `boundaries` ordina i coni per x locale e può fallire nelle curve strette.
