cmake_minimum_required(VERSION 3.10)
project(braco_camera)

find_package(ament_cmake REQUIRED)

# A Python node, installed like a program: ros2 run braco_camera camera
install(PROGRAMS scripts/camera.py DESTINATION lib/${PROJECT_NAME} RENAME camera)
# PC only: camera_calibration is not a dependency, so the Jetson image does not get it
install(PROGRAMS scripts/calibrate.sh DESTINATION lib/${PROJECT_NAME} RENAME calibrate)
# Data only: rviz2 is not a dependency, so the Jetson image does not get it
install(DIRECTORY rviz DESTINATION share/${PROJECT_NAME})
# The measured calibration: camera_info_url package://braco_camera/config/camera.yaml
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_camera test/test_camera.py)
  ament_add_pytest_test(test_rviz test/test_rviz.py)
endif()

ament_package()
