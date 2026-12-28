# Tutorial: simulare lo stack driverless in FSDS

## Panoramica

Il tutorial porta da un PC **Windows** fino allo stack driverless completo che guida in FSDS: percezione stereo, database coni, EKF, planning e controllo.

Le parti girano in due posti:

- **Windows**: il simulatore FSDS (`FSDS.exe`), che usa direttamente la scheda video.
- **WSL2 con Ubuntu 24.04**: ROS 2 Jazzy, il bridge FSDS, tutti i nodi del team, `driverless_bringup` e RViz. Le finestre grafiche di Linux (RViz) si aprono su Windows da sole.

Il bridge in WSL2 si collega al simulatore su Windows via rete (porta 41451). È il passo più delicato dell’installazione, al punto 2.5.

I passi, in ordine:

1. Installare WSL2, Ubuntu 24.04 e ROS 2 Jazzy.
2. Installare FSDS su Windows, preparare il repository in WSL2 e collegare le due parti.
3. Preparare il workspace ROS 2: bridge FSDS, pacchetti del team, patch, `driverless_bringup`.
4. Installare le dipendenze Python e il venv per YOLO/OpenVINO.
5. Compilare e verificare.
6. Lanciare le simulazioni, uno strato alla volta.
7. Controllare che ogni pezzo funzioni.

**Cartelle usate nel tutorial**

Su Windows:

- `C:\FSDS`: il simulatore scaricato.
- `C:\Users\<utente>\Formula-Student-Driverless-Simulator\settings.json`: il `settings.json` letto dal simulatore.

In WSL2 (Ubuntu), dove `~` è la home Linux:

- `~/Formula-Student-Driverless-Simulator`: repository FSDS, con il `settings.json` letto dal bridge e il workspace ROS 2 in `ros2/`.
- `~/Formula-Student-Driverless-Simulator/ros2/src`: pacchetti ROS 2 (bridge, `driverless`, `nodes`, `sensor_acquisition`, `cone_interfaces`, `driverless_bringup`).
- `~/Formula-Student-Driverless-Simulator/.venv`: venv Python per YOLO/OpenVINO.

Tenete il codice nel disco di Linux (`~`), non in `/mnt/c/...`: la compilazione è molto più lenta sui file di Windows. Da WSL2 i file di Windows si raggiungono in `/mnt/c/`; da Esplora file di Windows quelli di Linux in `\\wsl$\Ubuntu-24.04\home\<utente>`.

Se usate altre cartelle, cambiate i percorsi nei comandi e i percorsi assoluti nei nodi (`model_path` in `image_stereo.py`, argomento `stereo_venv` del launch).

## Passo 1: installare WSL2, Ubuntu e ROS 2 Jazzy

Si installa una volta. Se `ros2 --help` funziona già dentro Ubuntu, saltate al passo 2.

**1.0 WSL2 e Ubuntu 24.04 (su Windows)**

Aprite **PowerShell come amministratore** ed eseguite:

```powershell
wsl --install -d Ubuntu-24.04
```

Riavviate il PC: il riavvio serve una volta sola, per attivare la virtualizzazione di Windows. Al riavvio si apre Ubuntu (altrimenti cercate “Ubuntu 24.04” nel menu Start) e chie un nome utente e una password Linux.

Controllate da PowerShell che sia WSL2 e che la GPU sia visibile:

```powershell
wsl -l -v                  # Ubuntu-24.04 deve avere VERSION 2
wsl -d Ubuntu-24.04 nvidia-smi   # deve mostrare la scheda NVIDIA
```

Il driver NVIDIA si installa **solo su Windows** (dal sito NVIDIA o da GeForce Experience): non installate driver NVIDIA dentro Ubuntu.

Da qui in poi, fino al passo 2.1, **tutti i comandi vanno nel terminale di Ubuntu**.

**1.1 Repository di ROS 2**

```bash
sudo apt update && sudo apt install -y software-properties-common curl
sudo add-apt-repository universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
```

**1.2 ROS 2 e strumenti**

```bash
sudo apt install -y ros-jazzy-desktop ros-dev-tools python3-colcon-common-extensions python3-rosdep git git-lfs
```

**1.3 Pacchetti usati dallo stack**

```bash
sudo apt install -y ros-jazzy-robot-localization ros-jazzy-image-proc ros-jazzy-cv-bridge \
  ros-jazzy-message-filters ros-jazzy-tf2-ros ros-jazzy-tf2-tools ros-jazzy-tf2-geometry-msgs \
  ros-jazzy-rclcpp-components
```

**1.4 rosdep e ambiente**

```bash
sudo rosdep init      # solo la prima volta; se dice che esiste già, va bene
rosdep update
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

**Verifica:** in due terminali `ros2 run demo_nodes_cpp talker` e `ros2 run demo_nodes_py listener`. Il secondo deve stampare i messaggi del primo.

## Passo 2: installare FSDS e collegarlo a WSL2

FSDS ha due parti: il **simulatore**, un programma già compilato che su Windows è `FSDS.exe`, e il **repository**, che contiene il `settings.json` e il bridge ROS 2. Il simulatore va su Windows, il repository in Ubuntu. Usate la stessa versione per entrambi (qui v2.2.0).

**2.1 Simulatore (su Windows)**

1. Dalla pagina [Releases](https://github.com/FS-Driverless/Formula-Student-Driverless-Simulator/releases) scaricate la versione **v2.2.0 per Windows** (archivio .zip).
2. Estraetela in `C:\FSDS`.
3. Avviate `FSDS.exe`. Se Windows chiede di consentire l’accesso alla rete, consentite le **reti private**: è la connessione che userà il bridge.
4. Si apre il menu: scegliete una pista e premete Run. Se vedete l’auto in pista, il simulatore funziona; chiudetelo.

**2.2 Repository (in Ubuntu)**

```bash
cd ~
git clone -b simulation --recurse-submodules https://github.com/UnicalRepartoCorse/Formula-Student-Driverless-Simulator.git
cd ~/Formula-Student-Driverless-Simulator
git submodule update --init --recursive
git lfs install && git lfs pull
```

È il fork del team, branch `simulation`: contiene il bridge FSDS e, in `ros2/src/`, tutti i pacchetti dello stack (`driverless`, `nodes`, `sensor_acquisition`, `cone_interfaces`, `driverless_bringup`). La cartella deve chiamarsi esattamente `~/Formula-Student-Driverless-Simulator`: è lì che il bridge cerca il `settings.json`.

**2.3 Libreria AirSim (in Ubuntu, una volta)**

```bash
cd ~/Formula-Student-Driverless-Simulator/AirSim
./setup.sh
```

Serve per compilare il bridge al passo 3.

**2.4 settings.json (in due posti)**

Simulatore e bridge devono leggere lo **stesso** `settings.json`. Il simulatore, su Windows, lo cerca nella cartella `Formula-Student-Driverless-Simulator` della home di Windows; il bridge, in Ubuntu, in quella della home Linux. Copiate quello corretto (in `driverless_bringup/patches/fsds/`, con le camere `left` e `right`) in entrambe. Da Ubuntu, sostituendo `<utente>` con il vostro utente Windows:

```bash
S=~/Formula-Student-Driverless-Simulator/ros2/src/driverless_bringup/patches/fsds/settings.json
cp $S ~/Formula-Student-Driverless-Simulator/settings.json
mkdir -p /mnt/c/Users/<utente>/Formula-Student-Driverless-Simulator
cp $S /mnt/c/Users/<utente>/Formula-Student-Driverless-Simulator/settings.json
```

Se il simulatore non lo legge (le camere non compaiono), mettete una copia anche nella cartella di `FSDS.exe`. Ogni volta che cambiate `settings.json`, aggiornate tutte le copie.

Posizione delle camere nel file (verificata nelle prove): `left` a `X: 1.0, Y: 0.16, Z: 0.7`, `right` a `X: 1.0, Y: -0.16, Z: 0.7`. In FSDS X è avanti, Y a sinistra e Z in alto: con Y invertite le immagini sono scambiate e la stereo non funziona, con Z negativo la camera finisce sotto il terreno, con X negativo vede la propria auto. Il campo visivo di default è 90° (`FOV_Degrees`).

**2.5 Rete tra Ubuntu e Windows**

Il bridge in Ubuntu deve raggiungere FSDS su Windows alla porta 41451. Il vostro `settings.json` ha già `"LocalHostIp": "0.0.0.0"`, che fa accettare a FSDS connessioni dall’esterno.

*Windows 11 (consigliato): rete “mirrored”*, così Ubuntu raggiunge Windows su `localhost` e non serve altro. Create il file `C:\Users\<utente>\.wslconfig` con:

```ini
[wsl2]
networkingMode=mirrored
```

poi in PowerShell:

```powershell
wsl --shutdown
```

Riaprite Ubuntu.

*Windows 10, o se mirrored non funziona:* il bridge deve usare l’IP di Windows visto da Ubuntu, e la porta va aperta nel firewall.

```bash
ip route show | grep -i default | awk '{print $3}'   # in Ubuntu: IP di Windows
```

```powershell
# PowerShell come amministratore
New-NetFirewallRule -DisplayName "FSDS 41451" -Direction Inbound -Protocol TCP -LocalPort 41451 -Action Allow
```

In questo caso il bridge si lancia a parte, con l’IP (vedi passo 6.2).

**Verifica del collegamento** (con FSDS in Run su Windows):

```bash
sudo apt install -y netcat-openbsd
nc -zv localhost 41451          # mirrored: deve rispondere "succeeded"
nc -zv <IP di Windows> 41451    # senza mirrored
```

Se non risponde, il bridge non si collegherà: controllate firewall e `.wslconfig` prima di andare avanti.

## Passo 3: preparare il workspace ROS 2

Il workspace è `~/Formula-Student-Driverless-Simulator/ros2`. Nel branch `simulation` `src/` contiene già tutto: il bridge (`fsds_ros2_bridge`), i messaggi `fs_msgs`, i pacchetti del team e `driverless_bringup`.

**3.1 Pacchetti del team**

Controllate che ci siano tutti:

```bash
ls ~/Formula-Student-Driverless-Simulator/ros2/src
# devono esserci: fsds_ros2_bridge  fs_msgs  driverless  nodes  sensor_acquisition  cone_interfaces  driverless_bringup
```

Controllate che ci siano anche questi file, che i nodi leggono all’avvio:

| Pacchetto | File necessari |
| --- | --- |
| `driverless` | `config/rrt_node.yaml`, `config/global_planner.yaml`; `driverless/utils/` con `collision_checker.py`, `utils.py`, `plan_logger.py`; un `__init__.py` in `driverless/`, `utils/`, `path_planning/`, `controller/` |
| `sensor_acquisition` | `config/ekf.yaml`, `config/sensor_params.yaml`, `config/CAN3__Sensori.dbc`; `launch/static_tf.launch.py`, `launch/localization.launch.py` |
| `cone_interfaces` | `msg/ConeEntry.msg`, `msg/ConeEntryArray.msg`, `msg/Segment.msg`, `srv/RetrieveCones.srv` |
| `nodes` | `nodes/custom_b_openvino_model/` (modello YOLO esportato in OpenVINO) |

**3.2 driverless**

`driverless` si usa così com’è nel repository del team, senza modifiche. Controllate solo che il suo `setup.py` installi i file di configurazione e dichiari l’eseguibile `global_node`:

```bash
grep -n "config\|global_node" ~/Formula-Student-Driverless-Simulator/ros2/src/driverless/setup.py
```

Devono comparire una riga con `share/' + package_name + '/config'` e una con `global_node = driverless.path_planning.global_planner.global_node:main`. Se mancano, `driverless_bringup/patches/driverless/setup.py` è un esempio da cui copiarle, con il percorso di `global_node` adattato a dove sta il file nel vostro pacchetto.

**3.3 Due controlli a mano**

- Nel nuovo `driverless/setup.py`, la riga `global_node = driverless.path_planning.global_node:main` presuppone che `global_node.py` stia in `driverless/path_planning/`. Se sta altrove, correggete il percorso.
- Il Pure Pursuit in `driverless/controller/pure_pursuit.py` deve essere la versione “per il testing dei planner”, quella con i parametri `path_topic` e `v_max`.

## Passo 4: dipendenze Python

I nodi del team usano due ambienti Python: quello di sistema (ROS, planning, localizzazione) e un venv con YOLO e OpenVINO solo per la percezione. Il launch aggiunge il venv al solo nodo `image_stereo`.

**4.1 Pacchetti di sistema**

```bash
sudo apt install -y python3-numpy python3-scipy python3-yaml python3-opencv python3-pip python3-venv
# solo per global_node (QP della raceline):
pip install --user --break-system-packages quadprog
```

**4.2 Venv per la percezione**

```bash
python3 -m venv ~/Formula-Student-Driverless-Simulator/.venv
source ~/Formula-Student-Driverless-Simulator/.venv/bin/activate
pip install ultralytics openvino "numpy<2"
deactivate
```

`numpy<2` è importante: `cv_bridge` di ROS 2 Jazzy è compilato per numpy 1.x. Con numpy 2 nel venv, `image_stereo` si ferma all’avvio con un errore di import di numpy.

Il percorso delle librerie del venv è `~/Formula-Student-Driverless-Simulator/.venv/lib/python3.12/site-packages`, il valore predefinito dell’argomento `stereo_venv` del launch. Su un altro PC passatelo con `stereo_venv:=<percorso>`.

**4.3 Modello YOLO**

`image_stereo.py` carica il modello da un percorso assoluto (`/home/lenovo/.../custom_b_openvino_model`). Su un PC con un altro utente cambiate `model_path` nel file, oppure create la stessa cartella.

## Passo 5: compilare e verificare

**5.1 Dipendenze dichiarate nei pacchetti**

```bash
cd ~/Formula-Student-Driverless-Simulator/ros2
rosdep install --from-paths src --ignore-src -r -y
```

**5.2 Compilazione**

```bash
cd ~/Formula-Student-Driverless-Simulator/ros2
colcon build --symlink-install
source install/setup.bash
```

`--symlink-install` collega i file Python invece di copiarli: dopo una modifica a un nodo Python non serve ricompilare. Si ricompila solo per pacchetti nuovi, nuovi eseguibili in `setup.py`, file di config o messaggi. Per compilare un solo pacchetto: `colcon build --symlink-install --packages-select driverless`.

**5.3 Ambiente in ogni terminale**

```bash
echo "source ~/Formula-Student-Driverless-Simulator/ros2/install/setup.bash" >> ~/.bashrc
```

Ogni terminale nuovo avrà ROS e il workspace già caricati.

**5.4 Verifica**

```bash
ros2 pkg executables driverless          # centerline_node, global_node, pure_pursuit, rrt_node
ros2 pkg executables nodes               # database, image_listener, image_stereo, visual
ros2 pkg executables sensor_acquisition  # gps_can, gps_path, imu_can, wheel_can, wheel_odometry, ...
ros2 pkg executables driverless_bringup  # fsds_sensor_adapter
ros2 interface show fs_msgs/msg/Track
ros2 interface show cone_interfaces/msg/ConeEntryArray
ls install/driverless/share/driverless/config   # rrt_node.yaml, global_planner.yaml
```

Se un eseguibile manca, controllate gli `entry_points` del suo `setup.py`. Se manca la cartella `config` di `driverless`, la patch di `setup.py` non è stata applicata.

## Passo 6: lanciare le simulazioni

**6.1 Windows: simulatore**

Avviate `C:\FSDS\FSDS.exe`, scegliete la pista e premete Run. Lasciatelo aperto.

Poi aprite **Ubuntu** (menu Start → Ubuntu 24.04, o il Terminale di Windows): tutti i comandi seguenti vanno lì. Ogni terminale di Ubuntu che aprite è un terminale separato della stessa macchina Linux.

**6.2 Terminale Ubuntu 1: stack (un comando per strato)**

| Strato | Comando (dopo `ros2 launch driverless_bringup sim.launch.py`) | Coni ai planner | Posa |
| --- | --- | --- | --- |
| 1 | `rviz:=true` | veri | vera |
| 2a | `localization:=true rviz:=true` | veri | vera (EKF in parallelo) |
| 2b | `odom_source:=ekf rviz:=true` | veri | EKF |
| 3a | `perception:=true  rviz:=true` | veri (percezione in parallelo) | vera |
| 3b | `perception:=true cones_source:=perception rviz:=true` | percezione | vera |
| 4 | `cones_source:=perception odom_source:=ekf rviz:=true` | percezione | EKF |

Sensori simulati di FSDS (PC con buone prestazioni)
Con la localizzazione accesa (strati 2a, 2b, 4), di default l’adattatore fsds_sensor_adapter ricava velocità ruote e yaw rate dalla posa vera di FSDS (sensor_source:=ground_truth), con rumore aggiunto. Serve sui PC che fanno girare FSDS a circa 10 fps: lì la fisica avanza di 1/30 s per frame mentre i timestamp avanzano del tempo reale del frame, e GSS e IMU di FSDS risultano circa 3 volte troppo veloci rispetto all’orologio di ROS.
Su un PC che fa girare FSDS a circa 30 fps i due tempi coincidono e si usano direttamente i sensori simulati di FSDS (GSS e IMU), come i sensori veri sulla vettura:
ros2 launch driverless_bringup sim.launch.py odom_source:=ekf sensor_source:=fsds rviz:=true

**Senza rete mirrored (passo 2.5)** il bridge va lanciato a parte con l’IP di Windows. Prima controllate come si chiama l’argomento dell’indirizzo:

```bash
ros2 launch fsds_ros2_bridge fsds_ros2_bridge.launch.py --show-args
```

Poi, nel terminale Ubuntu 2 (se l’argomento si chiama `host`):

```bash
ros2 launch fsds_ros2_bridge fsds_ros2_bridge.launch.py host:=<IP di Windows>
```

e nel terminale Ubuntu 1 lo stack con `bridge:=false`, per esempio:

```bash
ros2 launch driverless_bringup sim.launch.py bridge:=false rviz:=true
```

I comandi vanno in un terzo terminale, con lo stack acceso.
