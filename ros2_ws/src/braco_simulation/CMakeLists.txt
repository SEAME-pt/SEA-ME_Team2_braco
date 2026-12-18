cmake_minimum_required(VERSION 3.10)
project(braco_simulation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config worlds models DESTINATION share/${PROJECT_NAME})
# Moves in Gazebo, then (--real) on the real arm: ros2 run braco_simulation park.py [--real]
# The scripts import braco_arm.py from their own folder: install it next to them.
install(PROGRAMS scripts/move_arm_example.py scripts/move_joint.py scripts/park.py
  scripts/sim_to_real.py scripts/gz_track_arm.sh scripts/sim_servos.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/braco_arm.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_scripts test/test_scripts.py)
  ament_add_pytest_test(test_lab_bench test/test_lab_bench.py)
  ament_add_pytest_test(test_braco_arm test/test_braco_arm.py)
  # The launch descriptions, built without starting Gazebo; on its own ROS domain, as one test
  # looks for a /controller_manager
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_pytest_test(test_launch test/test_launch.py)
  # arm_driver's service names, served by sim_servos.py: on its own domain too
  ament_add_ros_isolated_pytest_test(test_sim_servos test/test_sim_servos.py)
endif()

ament_package()
