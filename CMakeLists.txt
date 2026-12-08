cmake_minimum_required(VERSION 3.5)
project(rfid_amcl_node)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

# Required dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rfid_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# Include directories
include_directories(include)

# Filter library, shared by the node and the tests
add_library(rfid_amcl_filter STATIC
  src/rfid_amcl/differential_motion_model.cpp
  src/rfid_amcl/particle_filter.cpp
  src/rfid_amcl/particle.cpp
  src/rfid_amcl/output_smoother.cpp
)
ament_target_dependencies(rfid_amcl_filter
                          geometry_msgs
                          nav_msgs
                          rfid_msgs)

# Add executable for running the node
add_executable(rfid_amcl_node 
  src/rfid_amcl/run_rfid_amcl_node.cpp
  src/rfid_amcl/rfid_amcl_node.cpp
)
target_link_libraries(rfid_amcl_node rfid_amcl_filter)
ament_target_dependencies(rfid_amcl_node 
                          rclcpp 
                          geometry_msgs
                          visualization_msgs
                          std_msgs
                          nav_msgs
                          rfid_msgs
                          tf2
                          tf2_ros
                          tf2_geometry_msgs)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_particle_filter test/test_particle_filter.cpp)
  target_link_libraries(test_particle_filter rfid_amcl_filter)
  ament_target_dependencies(test_particle_filter geometry_msgs nav_msgs rfid_msgs)
endif()

# Install targets
install(TARGETS
  rfid_amcl_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# Install params folder
install(DIRECTORY params/
  DESTINATION share/${PROJECT_NAME}/params
)

# Install header files
install(DIRECTORY include/
  DESTINATION include/
)

# Export dependencies
ament_package()