"""UAS composite CBF on galene (ROS 2, container ros2_launch_cbf_galene of docker-compose.galene.yml; ./launch is mounted at /launch).

cbf_pc_selector bins the obstacle clouds that scripts/galene/cbf_adapter.py sends through ros1_bridge (already in cbf_body) and publishes
/cbf_pc_selector/output_pc; composite_cbf filters the nominal acceleration /cbf/cmd_acc_nominal with it and publishes /cbf/cmd_acc_safe
(the adapter turns that into the MAVROS velocity setpoint). composite_cbf's own MAVROS output (~/safe_cmd_postarget) is not bridged.

CBF_SONAR=1 (env, set by run_live_planner_galene.sh): selector config with the sonar as a second sensor (cbf_pc_selector_galene_sonar.yaml).
CBF_EXTRA_PARAMS (env, optional): a composite_cbf params YAML loaded after composite_cbf_galene.yaml (tuning variants, e.g. the sim tests).
"""
import os

from launch import LaunchDescription
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.realpath(__file__))


def generate_launch_description():
    sonar = os.environ.get("CBF_SONAR", "0") == "1"
    selector_cfg = os.path.join(HERE, "cbf_pc_selector_galene_sonar.yaml" if sonar else "cbf_pc_selector_galene.yaml")
    return LaunchDescription([
        Node(
            package="cbf_pc_selector",
            executable="pc_selector_node",
            name="cbf_pc_selector",
            parameters=[selector_cfg],
            output="screen",
        ),
        Node(
            package="composite_cbf",
            executable="composite_cbf_node",
            name="composite_cbf",
            parameters=[os.path.join(HERE, "composite_cbf_galene.yaml")]
                       + ([os.environ["CBF_EXTRA_PARAMS"]] if os.environ.get("CBF_EXTRA_PARAMS") else []),
            remappings=[
                ("~/obstacles", "/cbf_pc_selector/output_pc"),
                ("~/odom", "/cbf/odom"),
                ("~/cmd_in", "/cbf/cmd_acc_nominal"),
                ("~/safe_cmd_twist", "/cbf/cmd_acc_safe"),
            ],
            output="screen",
        ),
    ])
