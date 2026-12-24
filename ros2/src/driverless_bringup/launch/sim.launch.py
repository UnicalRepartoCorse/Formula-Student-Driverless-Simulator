"""
Stack driverless completo in FSDS, acceso a strati.

Uso (FSDS gia' avviato, workspace sourciato):
  ros2 launch driverless_bringup sim.launch.py                         # strato 1: planning + controllo su ground truth
  ros2 launch driverless_bringup sim.launch.py localization:=true      # strato 2a: + localizzazione, solo da confrontare
  ros2 launch driverless_bringup sim.launch.py odom_source:=ekf        # strato 2b: planning e controllo sull'EKF
  ros2 launch driverless_bringup sim.launch.py perception:=true        # strato 3a: + percezione e database, solo confronto
  ros2 launch driverless_bringup sim.launch.py cones_source:=perception # strato 3b: planner sui coni della percezione
  ros2 launch driverless_bringup sim.launch.py cones_source:=perception odom_source:=ekf   # strato 4: stack completo
  aggiunte:  rviz:=true  global_planner:=true  bridge:=false  cone_pose:=ground_truth|global

Sorgenti dei dati:
  coni         /fsds/testing_only/track (ground_truth) oppure /mapping/cones del database (perception)
  odometria    /fsds/testing_only/odom (ground_truth), /odometry/global (ekf), /odometry/local (ekf_local)
  posa coni    TF fsds/map -> fsds/FSCar usata da image_stereo: dal global EKF (/odometry/global)
               quando la localizzazione e' accesa, altrimenti dal ground truth (via pure_pursuit)
  comandi      pure_pursuit -> /fsds/control_command
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node, SetParameter
from launch_ros.descriptions import ComposableNode

# Topic, come nel documento dell'architettura
GT_TRACK = '/fsds/testing_only/track'   # cones_topic, oggi ground truth
GT_ODOM = '/fsds/testing_only/odom'
DB_TRACK = '/mapping/cones'            # cones_topic dal database coni
EKF_ODOM = '/odometry/local'            # odom_local_topic
EKF_GLOBAL = '/odometry/global'         # odom_global_topic, posa per il database coni
EKF_GLOBAL_FSCAR = '/odometry/global_fscar'  # global EKF spostato da base_link all'origine dell'auto FSDS
CENTERLINE = '/track/centerline'        # centerline_topic
TRAJECTORY = '/planning/trajectory'     # trajectory_topic

ARGS = [
    ('bridge', 'true', 'Avvia il bridge FSDS (false se lo lanci a parte)'),
    ('rviz', 'false', 'Avvia RViz2'),
    ('localization', 'false', 'Adattatore sensori, wheel_odometry, EKF e navsat_transform'),
    ('odom_source', 'ground_truth', 'Odometria di planning e controllo: ground_truth | ekf (globale) | ekf_local'),
    ('cones_source', 'ground_truth', 'Coni per i planner: ground_truth | perception'),
    ('perception', 'false', 'Percezione stereo e database coni accesi, planner ancora sui coni veri'),
    ('cone_pose', 'auto', 'Posa per mettere i coni in mappa: auto | ground_truth | global '
                          '(auto = global se la localizzazione e\' accesa)'),
    ('yaw_offset', '1.5708', 'yaw_offset di navsat_transform in FSDS (misurato: con 0 il GPS esce ruotato di -90 gradi)'),
    ('sim_time', 'true', 'Tutti i nodi (tranne il bridge) nel tempo di FSDS, con /clock dall\'adattatore'),
    ('navsat_local_cartesian', 'true', 'use_local_cartesian in navsat_transform: piano locale invece di UTM '
                                       '(evita la rotazione della griglia UTM, misurata ~1 grado in FSDS)'),
    ('sensor_source', 'ground_truth', 'Velocita\' ruote e yaw rate: ground_truth (dalla posa vera, coerenti) | fsds'),
    ('gps_x', '0.0', 'x di gps_link rispetto a base_link in simulazione. In FSDS il GPS e\' nell\'origine dell\'auto e '
                     'base_link coincide con essa (vedi README); static_tf.launch.py della vettura ha 1.365'),
    ('gps_y', '0.0', 'y di gps_link rispetto a base_link'),
    ('gps_delay', '0.0', 'Anticipo del timestamp del GPS (s). Misurato: il GPS di FSDS non ha ritardo'),
    ('ekf_predict', 'true', 'predict_to_current_time negli EKF: posa prevista all\'istante attuale, non '
                            'a quello dell\'ultima misura (riduce il ritardo della posa)'),
    ('imu_yaw_scale', '1.0', 'Scala dello yaw rate dell\'IMU di FSDS (solo sensor_source:=fsds)'),
    ('gps_variance', '2.5', 'Varianza della posizione GPS (m^2) data all\'EKF. 2.5 come gps_can_node; piu\' alta = '
                            'l\'EKF segue di piu\' ruote e IMU e meno il GPS (rumoroso e in ritardo in FSDS)'),
    ('gss_scale', '1.0', 'Scala della velocita\' GSS di FSDS (solo sensor_source:=fsds; cambia con gli fps)'),
    ('publish_clock', 'false', '/clock pubblicato anche dall\'adattatore (il bridge FSDS lo pubblica gia\')'),
    ('base_link_to_fscar_x', '0.0', 'Distanza base_link -> origine auto FSDS lungo x (0: in simulazione coincidono)'),
    ('v_max', '', 'Se dato, sovrascrive v_max del Pure Pursuit (intero, m/s), es. 3 per provare l\'EKF'),
    ('a_lat', '', 'Se dato, sovrascrive a_lat del Pure Pursuit (m/s^2), es. 1.5'),
    ('lookahead_gain', '', 'Se dato, sovrascrive lookahead_gain del Pure Pursuit (s), es. 1.4'),
    ('lookahead_min', '', 'Se dato, sovrascrive lookahead_min del Pure Pursuit (m), es. 4.0'),
    ('lookahead_max', '', 'Se dato, sovrascrive lookahead_max del Pure Pursuit (m)'),
    ('global_planner', 'false', 'global_node (si attiva solo con il segnale di fine giro)'),
    ('stereo_venv', '/home/lenovo/Formula-Student-Driverless-Simulator/.venv/lib/python3.12/site-packages',
     'site-packages del venv con ultralytics/openvino per image_stereo'),
]


def _flag(context, name):
    return LaunchConfiguration(name).perform(context).strip().lower() in ('1', 'true', 'yes', 'on')


def _setup(context):
    odom_source = LaunchConfiguration('odom_source').perform(context).strip()
    if odom_source not in ('ground_truth', 'ekf', 'ekf_local'):
        raise RuntimeError(f"odom_source deve essere 'ground_truth', 'ekf' o 'ekf_local', non '{odom_source}'")
    use_ekf = odom_source in ('ekf', 'ekf_local')
    use_loc = _flag(context, 'localization') or use_ekf  # l'EKF serve anche a odom_source:=ekf
    # ekf = global EKF: e' nello stesso frame dei coni (map / fsds/map). L'EKF locale sta in odom,
    # che deriva (misurato: ~65 gradi di yaw dopo un giro): con i coni in mappa i planner li
    # vedrebbero ruotati. ekf_local resta disponibile per confronto.
    # Con ekf i planner ricevono il global EKF spostato sull'origine dell'auto FSDS (come il ground
    # truth): rrt_node e pure_pursuit arretrano gia' di lr dal baricentro, con base_link (asse
    # posteriore) lo farebbero due volte.
    odom = {'ground_truth': GT_ODOM, 'ekf': EKF_GLOBAL_FSCAR, 'ekf_local': EKF_ODOM}[odom_source]
    cones_source = LaunchConfiguration('cones_source').perform(context).strip()
    if cones_source not in ('ground_truth', 'perception'):
        raise RuntimeError(f"cones_source deve essere 'ground_truth' o 'perception', non '{cones_source}'")
    use_perc = _flag(context, 'perception') or cones_source == 'perception'
    cones = DB_TRACK if cones_source == 'perception' else GT_TRACK
    cone_pose = LaunchConfiguration('cone_pose').perform(context).strip()
    if cone_pose not in ('auto', 'ground_truth', 'global'):
        raise RuntimeError(f"cone_pose deve essere 'auto', 'ground_truth' o 'global', non '{cone_pose}'")
    if cone_pose == 'auto':
        cone_pose = 'global' if use_loc else 'ground_truth'
    use_global_tf = cone_pose == 'global'
    use_loc = use_loc or use_global_tf  # il global EKF serve anche qui

    sensor_share = get_package_share_directory('sensor_acquisition')
    actions = [LogInfo(msg=f'[sim] odometria per planning e controllo: {odom}; coni: {cones}; '
                           f'TF dell\'auto per i coni: {EKF_GLOBAL if use_global_tf else odom}')]

    # --- Bridge FSDS -------------------------------------------------------------------------
    # Il bridge resta sull'orologio di sistema: i timestamp dei suoi messaggi sono gia' l'ora di FSDS.
    if _flag(context, 'bridge'):
        actions.append(GroupAction(scoped=True, actions=[
            SetParameter(name='use_sim_time', value=False),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('fsds_ros2_bridge'), 'launch', 'fsds_ros2_bridge.launch.py')))]))

    # --- Tempo della simulazione ------------------------------------------------------------
    # Tutti i nodi da qui in poi usano /clock, l'ora di FSDS pubblicata dal bridge
    # (/fsds/ros_bridge), la stessa dei timestamp dei suoi messaggi. L'adattatore parte sempre:
    # con publish_clock:=true pubblicherebbe un secondo /clock e l'orologio salterebbe.
    sim_time = _flag(context, 'sim_time')
    adapter_params = {'sensor_source': LaunchConfiguration('sensor_source').perform(context),
                      'gss_scale': float(LaunchConfiguration('gss_scale').perform(context)),
                      'gps_delay': float(LaunchConfiguration('gps_delay').perform(context)),
                      'imu_yaw_scale': float(LaunchConfiguration('imu_yaw_scale').perform(context)),
                      'gps_position_variance': float(LaunchConfiguration('gps_variance').perform(context))}
    if sim_time:
        actions += [SetParameter(name='use_sim_time', value=True),
                    Node(package='driverless_bringup', executable='fsds_sensor_adapter',
                         name='fsds_sensor_adapter', output='screen',
                         parameters=[{'publish_clock': _flag(context, 'publish_clock'), **adapter_params}])]

    # --- Planning e controllo ----------------------------------------------------------------
    # v_max nel Pure Pursuit e' dichiarato intero: va passato come int, altrimenti il nodo rifiuta il tipo.
    pp_params = {'path_topic': TRAJECTORY}
    v_max = LaunchConfiguration('v_max').perform(context).strip()
    a_lat = LaunchConfiguration('a_lat').perform(context).strip()
    if v_max:
        pp_params['v_max'] = int(round(float(v_max)))
    if a_lat:
        pp_params['a_lat'] = float(a_lat)
    for name in ('lookahead_gain', 'lookahead_min', 'lookahead_max'):
        val = LaunchConfiguration(name).perform(context).strip()
        if val:
            pp_params[name] = float(val)
    actions += [
        Node(package='nodes', executable='visual', name='cone_visualizer', output='screen'),
        Node(package='driverless', executable='centerline_node', name='centerline_calculator', output='screen',
             parameters=[{'cone_topic': cones, 'odom_topic': odom, 'centerline_topic': CENTERLINE}]),
        # Gli altri parametri arrivano da driverless/config/rrt_node.yaml (installato con setup.py)
        Node(package='driverless', executable='rrt_node', name='rrt_path_planner', output='screen',
             parameters=[{'cones_topic': cones, 'centerline_topic': CENTERLINE,
                          'odom_topic': odom, 'trajectory_topic': TRAJECTORY}]),
        # pure_pursuit legge l'odometria da /fsds/testing_only/odom scritto nel codice: remap per l'EKF.
        # Pubblica anche la TF fsds/map -> fsds/FSCar dalla sua odometria: con la posa globale per i
        # coni la sua /tf viene deviata su un topic che nessuno legge, e la TF la pubblica global_pose_tf.
        Node(package='driverless', executable='pure_pursuit', name='pure_pursuit_controller', output='screen',
             parameters=[pp_params],
             remappings=([(GT_ODOM, odom)] if use_ekf else [])
             + ([('/tf', '/pure_pursuit/tf_unused')] if use_global_tf else [])),
    ]
    if _flag(context, 'global_planner'):
        actions.append(Node(package='driverless', executable='global_node', name='global_planner_node',
                            output='screen', parameters=[{'cones_topic': cones, 'centerline_topic': CENTERLINE}]))

    # --- Localizzazione ----------------------------------------------------------------------
    if use_loc:
        ekf_yaml = os.path.join(sensor_share, 'config', 'ekf.yaml')
        # I messaggi di FSDS arrivano a raffiche (fino a ~0.6 s tra timestamp e arrivo) e le misure
        # dell'adattatore hanno il timestamp al centro della finestra: gli EKF devono poter fondere
        # misure piu' vecchie dell'ultima (smooth_lagged_data) invece di scartarle.
        ekf_extra = {'use_sim_time': sim_time, 'predict_to_current_time': _flag(context, 'ekf_predict'),
                     'smooth_lagged_data': True, 'history_length': 2.0}
        ekf_global_extra = ekf_extra
        yaw_offset = float(LaunchConfiguration('yaw_offset').perform(context))
        if not sim_time:  # con sim_time l'adattatore e' gia' partito (pubblica /clock)
            actions.append(Node(package='driverless_bringup', executable='fsds_sensor_adapter',
                                name='fsds_sensor_adapter', output='screen',
                                parameters=[{'restamp': True, **adapter_params}]))
        actions += [
            Node(package='sensor_acquisition', executable='wheel_odometry', name='wheel_odometry', output='screen',
                 parameters=[os.path.join(sensor_share, 'config', 'sensor_params.yaml')]),
            # Le stesse TF statiche di sensor_acquisition/launch/static_tf.launch.py (imu_link, gps_link
            # rispetto a base_link), con la posizione del GPS da argomento. In simulazione base_link coincide
            # con l'origine dell'auto FSDS, dove FSDS mette il GPS: gps_link a (0, 0). Con il braccio di leva
            # di 1.365 m navsat_transform, con yaw_offset 90 gradi, lo applicava ruotato (1.4 m di lato).
            Node(package='tf2_ros', executable='static_transform_publisher', name='imu_static_tf',
                 arguments=['--x', '0.500', '--y', '0.000', '--z', '0.315', '--yaw', '0.0', '--pitch', '0.0',
                            '--roll', '0.0', '--frame-id', 'base_link', '--child-frame-id', 'imu_link']),
            Node(package='tf2_ros', executable='static_transform_publisher', name='gps_static_tf',
                 arguments=['--x', LaunchConfiguration('gps_x').perform(context),
                            '--y', LaunchConfiguration('gps_y').perform(context), '--z', '0.655',
                            '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0',
                            '--frame-id', 'base_link', '--child-frame-id', 'gps_link']),
            # Gli stessi tre nodi di sensor_acquisition/launch/localization.launch.py, con lo stesso
            # ekf.yaml e gli stessi remap. yaw_offset di navsat_transform si puo' cambiare da qui
            # (yaw_offset:=...) senza toccare ekf.yaml; il default 0 e' lo stesso di ekf.yaml:
            # in FSDS fsds/map e' gia' orientato est/nord e l'auto parte rivolta a est.
            Node(package='robot_localization', executable='ekf_node', name='ekf_local', output='screen',
                 parameters=[ekf_yaml, ekf_extra],
                 remappings=[('odometry/filtered', 'odometry/local')]),
            Node(package='robot_localization', executable='ekf_node', name='ekf_global', output='screen',
                 parameters=[ekf_yaml, ekf_global_extra],
                 remappings=[('odometry/filtered', 'odometry/global')]),
            Node(package='robot_localization', executable='navsat_transform_node', name='navsat_transform',
                 output='screen', parameters=[ekf_yaml, {'use_sim_time': sim_time, 'yaw_offset': yaw_offset,
                                                       'use_local_cartesian': _flag(context, 'navsat_local_cartesian')}],
                 remappings=[('odometry/filtered', 'odometry/global')]),
            # In simulazione map (EKF) e fsds/map (FSDS) nascono nello stesso punto: li collego per vederli
            # insieme in RViz. Se GPS e ground truth risultano ruotati, vedi yaw_offset nel README.
            Node(package='tf2_ros', executable='static_transform_publisher', name='fsds_map_to_map',
                 arguments=['--frame-id', 'fsds/map', '--child-frame-id', 'map']),
            Node(package='sensor_acquisition', executable='gps_path', name='gps_path', output='screen',
                 parameters=[{'frame_id': 'map'}]),
        ]
    if use_global_tf or odom_source == 'ekf':
        dx = float(LaunchConfiguration('base_link_to_fscar_x').perform(context))
        actions.append(Node(package='driverless_bringup', executable='global_pose_tf', name='global_pose_tf',
                            output='screen', parameters=[{'odom_topic': EKF_GLOBAL, 'base_link_to_fscar_x': dx,
                                                          'publish_tf': use_global_tf,
                                                          'fscar_odom_topic': EKF_GLOBAL_FSCAR}]))

    # --- Percezione e database coni ---------------------------------------------------------
    # image_stereo porta i coni in fsds/map con la TF fsds/map -> fsds/FSCar: dal global EKF
    # (global_pose_tf) con cone_pose global, altrimenti da pure_pursuit sul ground truth.
    if use_perc:
        rect = lambda side: ComposableNode(  # noqa: E731
            package='image_proc', plugin='image_proc::RectifyNode', name=f'rectify_{side}',
            namespace=f'fsds/{side}', remappings=[('image', 'image_color'), ('camera_info', 'camera_info')],
            extra_arguments=[{'use_intra_process_comms': False}])
        actions.append(ComposableNodeContainer(
            name='stereo_rectify_container', namespace='fsds', package='rclcpp_components',
            executable='component_container_mt', composable_node_descriptions=[rect('left'), rect('right')],
            output='screen'))
        venv = LaunchConfiguration('stereo_venv').perform(context)
        actions.append(Node(
            package='nodes', executable='image_stereo', name='image_stereo', output='screen',
            additional_env={'PYTHONPATH': f"{venv}:{os.environ.get('PYTHONPATH', '')}"}))
        # il database pubblica su /mapping/cones (DB_TRACK), scritto nel codice
        actions.append(Node(package='nodes', executable='database', name='database', output='screen'))

    if _flag(context, 'rviz'):
        # Configurazione pronta: Fixed Frame fsds/map, vista dall'alto che segue l'auto, coni, centerline,
        # traiettorie, auto e lookahead; odometrie e debug presenti ma spenti (si accendono con la spunta).
        rviz_cfg = os.path.join(get_package_share_directory('driverless_bringup'), 'rviz', 'sim.rviz')
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                            arguments=['-d', rviz_cfg]))

    return actions


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in ARGS]
        + [OpaqueFunction(function=_setup)])
