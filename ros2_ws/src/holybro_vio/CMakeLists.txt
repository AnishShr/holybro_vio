cmake_minimum_required(VERSION 3.8)
project(holybro_vio)

find_package(ament_cmake REQUIRED)

# Built with --symlink-install, so edits to launch/ and config/ need no rebuild (new files do)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
# letvins_start.py imports openvins_start.py (the camera reading): both go to the same folder
install(PROGRAMS scripts/openvins_start.py scripts/letvins_start.py scripts/vio_pose.py scripts/gt_pose.py
                 scripts/replay_play.py scripts/gnss_fix.py scripts/gnss_relay.py scripts/px4_gt.py
                 scripts/pose_view.py
        DESTINATION lib/${PROJECT_NAME})

ament_package()
