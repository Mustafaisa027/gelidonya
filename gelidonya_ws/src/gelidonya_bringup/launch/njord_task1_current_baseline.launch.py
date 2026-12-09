import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    LogInfo,
    TimerAction,
)
from launch.launch_description_sources import (
    AnyLaunchDescriptionSource,
    PythonLaunchDescriptionSource,
)

from launch_ros.actions import Node


def generate_launch_description():
    home = Path.home()

    # =========================================================
    # MAVROS
    # =========================================================
    mavros_launch_file = os.path.join(
        get_package_share_directory('mavros'),
        'launch',
        'apm.launch',
    )

    mavros = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            mavros_launch_file
        ),
        launch_arguments={
            'fcu_url': (
                'serial:///dev/serial/by-id/'
                'usb-FTDI_FT232R_USB_UART_'
                'A50285BI-if00-port0:115200'
            ),
        }.items(),
    )

    # =========================================================
    # ZED 2i
    # =========================================================
    zed_launch_file = os.path.join(
        get_package_share_directory('zed_wrapper'),
        'launch',
        'zed_camera.launch.py',
    )

    zed = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            zed_launch_file
        ),
        launch_arguments={
            'camera_model': 'zed2i',
        }.items(),
    )

    # =========================================================
    # TASK SUPERVISOR
    # =========================================================
    task_supervisor = Node(
        package='gelidonya_mission',
        executable='task_supervisor_node',
        name='task_supervisor_node',
        output='screen',
        emulate_tty=True,
        parameters=[
            {
                'task_name': 'TASK1',
                'fcu_timeout_sec': 2.0,
            }
        ],
    )

    # =========================================================
    # YOLO PERCEPTION
    #
    # Model siniflari:
    # green, red, north, east, south, west
    # =========================================================
    yolo_perception = Node(
        package='gelidonya_perception',
        executable='yolo_perception_node',
        name='yolo_perception_node',
        output='screen',
        emulate_tty=True,
        parameters=[
            {
                'model_path': str(
                    home / 'Downloads' / 'best.pt'
                ),

                'image_topic': (
                    '/mavros/zed/rgb/color/rect/image'
                ),

                'confidence': 0.45,
                'image_size': 640,
                'inference_fps': 10.0,
                'device': '0',
                'use_half': True,
                'publish_annotated': True,
            }
        ],
    )

    # =========================================================
    # ZED MESAFE NODE
    # =========================================================
    zed_distance = Node(
        package='gelidonya_sensors',
        executable='zed_distance_node',
        name='zed_distance_node',
        output='screen',
        emulate_tty=True,
    )

    # =========================================================
    # TARGET SELECTOR
    #
    # Cardinal:
    # north / east / south / west
    #
    # Renkli dubalar:
    # red / green
    # =========================================================
    target_selector = Node(
        package='gelidonya_perception',
        executable='target_selector_node',
        name='target_selector_node',
        output='screen',
        emulate_tty=True,
        parameters=[
            {
                'detections_topic': '/detections',

                'rgb_topic': (
                    '/mavros/zed/rgb/color/rect/image'
                ),

                'depth_topic': (
                    '/mavros/zed/depth/depth_registered'
                ),

                'allowed_classes': [
                    'north',
                    'east',
                    'south',
                    'west',
                    'red',
                    'green',
                ],

                'min_confidence': 0.25,

                'min_depth_m': 0.50,
                'max_depth_m': 6.0,

                'inner_roi_ratio': 0.45,
                'min_valid_ratio': 0.20,

                'detection_timeout_sec': 0.75,
                'depth_timeout_sec': 0.50,
                'rgb_timeout_sec': 1.00,

                'lock_match_px': 300.0,

                # Kisa goruntu kayiplarinda hedefi hemen birakma.
                'lost_timeout_sec': 1.5,

                'switch_ratio': 0.80,
                'switch_confirm_frames': 1,

                'publish_hz': 10.0,
            }
        ],
    )

    # =========================================================
    # CARDINAL TRACKER
    #
    # Cardinal iki ayri algilamadan sonra confirmed olur.
    # =========================================================
    cardinal_tracker = Node(
        package='gelidonya_cardinal',
        executable='cardinal_tracker_node',
        name='cardinal_tracker_node',
        output='screen',
        emulate_tty=True,
        parameters=[
            {
                'confirm_time_sec': 0.0,
                'confirm_frames': 2,

                'lost_timeout_sec': 1.5,
                'raw_timeout_sec': 1.2,

                'offset_window': 3,

                'require_supervisor_running': False,
            }
        ],
        remappings=[
            (
                '/target_found',
                '/selected_target_found'
            ),
            (
                '/target_class',
                '/selected_target_class'
            ),
            (
                '/target_offset_x',
                '/selected_target_offset_x'
            ),
        ],
    )

    # =========================================================
    # TASK 1 GUIDANCE
    #
    # CARDINAL:
    # north/east/south/west -> cardinal kurali
    #
    # RENKLI DUBA:
    # RED   -> SANCAK / SAG tarafindan gec
    # GREEN -> ISKELE / SOL tarafindan gec
    # =========================================================
    task1_guidance = Node(
        package='gelidonya_mission',
        executable='task1_guidance_node',
        name='task1_guidance_node',
        output='screen',
        emulate_tty=True,
        parameters=[
            {
                'camera_hfov_deg': 110.0,

                # Hedeften yanal gecis mesafesi.
                'safe_clearance_m': 3.0,

                'approach_distance_m': 3.0,
                'exit_distance_m': 5.0,

                'minimum_target_distance_m': 0.5,
                'maximum_target_distance_m': 6.0,

                # Plan icin iki mesafe/konum ornegi.
                'plan_sample_count': 2,

                'input_timeout_sec': 2.5,
                'gps_timeout_sec': 3.0,

                'reach_radius_m': 1.5,
                'publish_hz': 5.0,

                # GERCEK KONTROL ACIK.
                'control_enabled': False,

                # Manevra bittikten sonra tekrar AUTO.
                'resume_auto': True,

                # Ayni hedefin hemen tekrar tetiklenmesini engelle.
                'rearm_after_sec': 2.5,

                # GUIDED sirasinda planlanan hedef kaybolursa
                # 1 saniye sonra AUTO'ya don.
                'cardinal_loss_return_sec': 1.0,

                # RED/GREEN iki ayri YOLO detection
                # mesajindan sonra dogrulanir.
                'buoy_confirm_frames': 2,

                # Renkli dubada kisa sureli detection kaybini
                # tolere et.
                'buoy_lost_timeout_sec': 1.5,

                # Guidance ancak supervisor RUNNING iken
                # AUTO'dan GUIDED'a gecebilir.
                'require_supervisor_running': True,
                'supervisor_timeout_sec': 2.0,

                # Kritik durumda HOLD.
                'safety_mode': 'HOLD',
            }
        ],
        remappings=[
            (
                '/cardinal/active',
                '/cardinal/confirmed'
            ),
            (
                '/cardinal/marker',
                '/cardinal/class'
            ),

            # Target selector'un bbox depth mesafesi.
            (
                '/target_distance',
                '/selected_target_distance'
            ),
        ],
    )

    # =========================================================
    # GECIKMELI BASLATMALAR
    # =========================================================

    delayed_yolo = TimerAction(
        period=8.0,
        actions=[
            LogInfo(
                msg='Starting YOLO perception...'
            ),
            yolo_perception,
        ],
    )

    delayed_distance = TimerAction(
        period=9.0,
        actions=[
            LogInfo(
                msg='Starting ZED distance node...'
            ),
            zed_distance,
        ],
    )

    delayed_target_selector = TimerAction(
        period=10.0,
        actions=[
            LogInfo(
                msg=(
                    'Starting target selector '
                    '(cardinal + red/green)...'
                )
            ),
            target_selector,
        ],
    )

    delayed_cardinal_tracker = TimerAction(
        period=11.0,
        actions=[
            LogInfo(
                msg='Starting cardinal tracker...'
            ),
            cardinal_tracker,
        ],
    )

    delayed_guidance = TimerAction(
        period=12.0,
        actions=[
            LogInfo(
                msg='Starting Task 1 guidance...'
            ),
            task1_guidance,
        ],
    )

    # =========================================================
    # LAUNCH
    # =========================================================
    return LaunchDescription([
        LogInfo(
            msg='Starting NJORD Task 1 system...'
        ),

        mavros,
        zed,
        task_supervisor,

        delayed_yolo,
        delayed_distance,
        delayed_target_selector,
        delayed_cardinal_tracker,
        delayed_guidance,
    ])
