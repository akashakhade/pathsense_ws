cmake_minimum_required(VERSION 3.8)
project(pathsense_description)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# ROS-independent mapping / routing / evaluation library (also usable without ROS)
ament_python_install_package(pathsense_core)

install(DIRECTORY urdf launch config rviz worlds web maps
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/arm_teleop_keyboard.py
  scripts/rviz_teleop_sim.py
  scripts/graph_navigator.py
  scripts/urdf_color_split.py
  scripts/phone_server.py
  scripts/map_fusion_node.py
  scripts/benchmark_runner.py
  scripts/make_maps.py
  scripts/build_graphs.py
  scripts/make_variants.py
  scripts/offline_planning_eval.py
  scripts/analyze_results.py
  scripts/run_experiments.sh
  scripts/demo.sh
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_core test/test_core.py)
endif()

ament_package()
