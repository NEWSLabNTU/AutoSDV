cmake_minimum_required(VERSION 3.5)
project(autosdv_launch)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

# vehicle_param: the launch helper that resolves a parameter file to the vehicle
# description's copy when it has one (tier4_planning_component.launch.xml)
ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_vehicle_param test/test_vehicle_param.py)
  ament_add_pytest_test(test_rig_compare test/test_rig_compare.py TIMEOUT 120)
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  config
  launch
  rviz
  scripts
)
