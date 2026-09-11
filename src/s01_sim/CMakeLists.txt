cmake_minimum_required(VERSION 3.8)
project(s01_sim)
find_package(ament_cmake REQUIRED)
install(DIRECTORY urdf config launch worlds meshes tests DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/range_adapter.py
  scripts/move_obstacle.py
  scripts/nav_params.py
  scripts/guide_waypoints.py
  scripts/prepare_model.py
  scripts/vla_contract.py
  scripts/dashboard.py
  scripts/entrypoint.sh
  scripts/run.sh
  scripts/verify_container.sh
  scripts/validate_sdf.py
  scripts/verify_live.py
  scripts/open_gui.sh
  scripts/cmd_vel_arbitrator.py
  scripts/teleop_keyboard.py
  scripts/generate_hand_collision_meshes.py
  scripts/audit_srdf_collisions.py
  DESTINATION lib/${PROJECT_NAME}
)
ament_package()
