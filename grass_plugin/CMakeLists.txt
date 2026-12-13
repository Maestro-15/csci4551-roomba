cmake_minimum_required(VERSION 3.8)
project(grass_plugin)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
find_package(rclcpp REQUIRED)
find_package(grass_msgs REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(Threads REQUIRED)

# Build plugin library
add_library(grass_plugin SHARED src/grass_plugin.cpp)
# Use C++17
target_compile_features(grass_plugin PUBLIC cxx_std_17)
# Link Gazebo libraries
target_link_libraries(grass_plugin
    gz-sim8::gz-sim8
    gz-plugin2::gz-plugin2
    Threads::Threads
)

# Deifne dependencies
ament_target_dependencies(grass_plugin
    rclcpp
    grass_msgs
)

# Install plugin
install(
    TARGETS grass_plugin
    LIBRARY DESTINATION lib
)

# Registers Gazebo plugin environment hook
# This was to avoid manual environment variable exports
ament_environment_hooks(
  "${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/grass_plugin.dsv.in"
)

ament_package()
