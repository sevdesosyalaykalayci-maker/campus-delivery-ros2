cmake_minimum_required(VERSION 3.8)
project(campus_delivery_gazebo)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)

# Gazebo system that walks the pedestrian actors (launch/pedestrians.launch.py).  Installed in
# lib/, which ros_gz_sim adds to GZ_SIM_SYSTEM_PLUGIN_PATH (via LD_LIBRARY_PATH).
add_library(campus_pedestrian_walker SHARED src/pedestrian_walker.cc)
target_link_libraries(campus_pedestrian_walker gz-sim::gz-sim gz-plugin::register)
install(TARGETS campus_pedestrian_walker LIBRARY DESTINATION lib)

install(DIRECTORY config launch models worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/generate_world.py scripts/campus_markers.py
        DESTINATION lib/${PROJECT_NAME})
# tools/ and data/ are offline map tools (docs/KAMPUS_PLANI.md); they are not installed.
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_campus_geo test/test_campus_geo.py)
  ament_add_pytest_test(test_world test/test_world.py)
  ament_add_pytest_test(test_pedestrians test/test_pedestrians.py)
endif()
ament_package()
