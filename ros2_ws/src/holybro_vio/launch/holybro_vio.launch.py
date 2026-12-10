"""Everything on the drone in one launch: the D435i (realsense.launch.py), OpenVINS with the camera pose, its status
line and the bag (openvins.launch.py) and, with gnss:=true, the UM982 RTK GNSS (gnss.launch.py), all from one YAML
(config/holybro_vio.yaml). On the companion, with the drone on the ground, still, motors off:

  ros2 launch holybro_vio holybro_vio.launch.py                       # bag of the VIO poses: ~/holybro_vio/data/<run>
  ros2 launch holybro_vio holybro_vio.launch.py record:=all           # the bag also holds the input (images, IMU)
  ros2 launch holybro_vio holybro_vio.launch.py record:=none          # no bag, nothing kept
  ros2 launch holybro_vio holybro_vio.launch.py run:=hover_1 config:=other.yaml
  ros2 launch holybro_vio holybro_vio.launch.py ground_truth:=mocap   # + the mocap's camera pose (README)
  ros2 launch holybro_vio holybro_vio.launch.py gnss:=true            # + the UM982: /gps/fix, also in the bag

The arguments are openvins.launch.py's (ros2 launch holybro_vio holybro_vio.launch.py -s lists them). If OpenVINS ends,
the launch ends, the camera (and the GNSS) with it; to restart only OpenVINS, run the launch files separately.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

HERE = os.path.join(get_package_share_directory("holybro_vio"), "launch")
ARGS = [
    ("config", "holybro_vio.yaml", "the settings: a file name in holybro_vio's config folder, or a path"),
    ("run", "", "the run's name (its folder); empty: the start time"),
    ("record", "poses", "poses: a bag of the VIO poses in <files.data_dir>/<run>/bag | all: also the input | none"),
    ("ground_truth", "none", "none | mocap: the mocap's camera pose, started at the VIO's first pose, also in the bag"),
    ("gnss", "false", "true: also the UM982 RTK GNSS (gnss.launch.py): its GPSFix on gnss.topic, also in the bag"),
]


def generate_launch_description():
    def include(name, args, condition=None):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(HERE, name)),
                                        launch_arguments={a: LaunchConfiguration(a) for a in args}.items(),
                                        condition=condition)

    return LaunchDescription([DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in ARGS] + [
        include("realsense.launch.py", ["config"]),
        include("openvins.launch.py", [n for n, _, _ in ARGS]),
        include("gnss.launch.py", ["config"], condition=IfCondition(LaunchConfiguration("gnss"))),
    ])
