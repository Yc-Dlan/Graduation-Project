cmake_minimum_required(VERSION 3.8)
project(traffic_light_plugin)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# --- DEPENDENCIES ---
find_package(ament_cmake REQUIRED)

# Ignition Gazebo (Fortress)
find_package(sdformat12 REQUIRED)
find_package(ignition-common4 REQUIRED)
find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-math6 REQUIRED)
find_package(ignition-msgs8 REQUIRED)
find_package(ignition-transport11 REQUIRED)

# --- TARGET DEFINITION ---
add_library(${PROJECT_NAME} SHARED
  src/core/led.cc
  src/core/traffic_light.cc
  src/gazebo/scene_parser.cc
  src/gazebo/service_manager.cc
  src/traffic_light_plugin.cc
)

target_include_directories(${PROJECT_NAME} PRIVATE
  include
  ${PROJECT_SOURCE_DIR}
)

target_link_libraries(${PROJECT_NAME}
  PRIVATE
    sdformat12::sdformat12
    ignition-common4::ignition-common4
    ignition-gazebo6::core
    ignition-math6::ignition-math6
    ignition-msgs8::ignition-msgs8
    ignition-transport11::ignition-transport11
)

# --- INSTALLATION ---
install(TARGETS ${PROJECT_NAME}
  LIBRARY DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY examples/models launch worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)
install(FILES ../PX4-gazebo-models/worlds/baylands.sdf
  DESTINATION share/${PROJECT_NAME}/worlds
)
install(PROGRAMS scripts/traffic_light_state
  DESTINATION lib/${PROJECT_NAME}
)

# Environment hooks
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")

ament_package()
