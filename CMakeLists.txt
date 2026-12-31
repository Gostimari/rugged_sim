cmake_minimum_required(VERSION 3.8)
project(rugged_sim)

# The sensor and fog plugins are CPU-intensive. colcon does not select a
# build type by default, which otherwise leaves these libraries unoptimized.
# Use the standard Release flags (no fast-math or architecture-specific
# flags) unless the caller explicitly chose a configuration.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# Dependencies of the Livox lidar simulation plugin built below
# (sources in src/livox_laser_simulation, messages in msg/).
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ament_index_cpp REQUIRED)
option(RUGGED_SIM_BUILD_GAZEBO_PLUGINS "Build Gazebo (gz-sim) C++ plugins" ON)

# gz-sim from the ROS 2 vendor packages. Lyrical ships the unsuffixed
# configs (gz-sim, gz-math, ...); Jazzy ships the versioned ones
# (gz-sim8, gz-math7, gz-msgs10, gz-transport13, gz-plugin2, with the
# plugin register split into its own gz-plugin2-register config).
# Detect once and map the link targets.
if(RUGGED_SIM_BUILD_GAZEBO_PLUGINS)
  find_package(gz-sim QUIET)
  if(gz-sim_FOUND)
    set(GZ_SIM_TARGET gz-sim::core)
    set(GZ_MATH_TARGET gz-math::core)
    set(GZ_MSGS_TARGET gz-msgs::core)
    set(GZ_TRANSPORT_TARGET gz-transport::core)
    set(GZ_PLUGIN_TARGET gz-plugin::gz-plugin-register)
  else()
    find_package(gz-sim8 REQUIRED)
    find_package(gz-math7 REQUIRED)
    find_package(gz-msgs10 REQUIRED)
    find_package(gz-transport13 REQUIRED)
    find_package(gz-plugin2 REQUIRED)
    find_package(gz-plugin2-register REQUIRED)
    set(GZ_SIM_TARGET gz-sim8::core)
    set(GZ_MATH_TARGET gz-math7::core)
    set(GZ_MSGS_TARGET gz-msgs10::core)
    set(GZ_TRANSPORT_TARGET gz-transport13::core)
    set(GZ_PLUGIN_TARGET gz-plugin2::register)
  endif()

  # /usr/local may contain an older Eigen (e.g. 3.3.x installed alongside the
  # Livox SDK) that shadows the system Eigen 3.4 and breaks gz/math/eigen3.hh.
  # Prefer the system Eigen explicitly, same guard as FAST_LIO_ROS2.
  include_directories(BEFORE SYSTEM "/usr/include/eigen3")
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CustomMessage.msg"
  "msg/CustomPoint.msg"
  "msg/CustomMsg.msg"
  DEPENDENCIES std_msgs
)

# Generator for the continuous track band mesh (belt_band.dae), attached
# statically to the track links of the URDF.
# The bunker's belt loop is the outline of the track moulded in bunker.STL,
# an explicit polygon (flat bottom run, raked front ramp, round rear end)
# instead of the convex hull of circles, with the return run lifted over
# the moulded belt surface. It is stored once, as the bk_loop_poly
# property of urdf/bunker.xacro, and read here so the band mesh and the
# TrackVisual loop can never drift apart (the plates ride the band).
# The polygon is read at configure time, so a change to the xacro has to
# re-run CMake, otherwise the band mesh would keep the previous outline.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
             ${CMAKE_CURRENT_SOURCE_DIR}/urdf/bunker.xacro)
file(READ ${CMAKE_CURRENT_SOURCE_DIR}/urdf/bunker.xacro _bunker_xacro)
string(REGEX MATCH "name=\"bk_loop_poly\"[ \t\r\n]*value=\"([^\"]*)\""
       _bunker_poly_match "${_bunker_xacro}")
set(BUNKER_BAND_POLY "${CMAKE_MATCH_1}")
if(BUNKER_BAND_POLY STREQUAL "")
  message(FATAL_ERROR
    "urdf/bunker.xacro: could not read the bk_loop_poly property, which the "
    "bunker belt band mesh is generated from")
endif()

add_executable(belt_band_generator src/belt_band_generator.cc)
# Runs on every build (it costs milliseconds) so the meshes always follow
# the geometry in the xacro files, not just the C++ sources.
add_custom_target(belt_band_meshes ALL
  # vl400: three-circle belt loop (default geometry of the generator)
  COMMAND ${CMAKE_CURRENT_BINARY_DIR}/belt_band_generator
          ${CMAKE_CURRENT_SOURCE_DIR}/meshes/belt_band.dae
  # bunker: the belt outline traced from the mesh with the return run
  # lifted over the moulded track surface - bk_loop_poly, the same polygon
  # the TrackVisual plugin rides the grousers along, so the plates always
  # sit on the band's outer face.
  COMMAND ${CMAKE_CURRENT_BINARY_DIR}/belt_band_generator
          ${CMAKE_CURRENT_SOURCE_DIR}/meshes/bunker_belt_band.dae
          --polygon "${BUNKER_BAND_POLY}"
          --half-width 0.056
          --thickness 0.018
          --label bunker
  DEPENDS belt_band_generator
  COMMENT "Generating the vl400 and bunker track band meshes"
)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(RUGGED_SIM_BUILD_GAZEBO_PLUGINS)
add_library(rugged_sim_plugin SHARED
  src/livox_laser_simulation/livox_lidar_system.cpp
  src/livox_laser_simulation/livox_depth_sampler.cpp
)
# Installed as liblivox_laser_simulation.so, the library name referenced
# by the <plugin filename="liblivox_laser_simulation.so"> block of the
# livox_hap.xacro sensor.
set_target_properties(rugged_sim_plugin PROPERTIES
  OUTPUT_NAME livox_laser_simulation)
target_include_directories(rugged_sim_plugin PRIVATE
  include
  ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp
)
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(rugged_sim_plugin
  "${cpp_typesupport_target}"
  rclcpp::rclcpp
  sensor_msgs::sensor_msgs
  geometry_msgs::geometry_msgs
  tf2_ros::tf2_ros
  ament_index_cpp::ament_index_cpp
  ${GZ_SIM_TARGET}
  ${GZ_MATH_TARGET}
  ${GZ_MSGS_TARGET}
  ${GZ_TRANSPORT_TARGET}
  ${GZ_PLUGIN_TARGET}
)

install(TARGETS rugged_sim_plugin
  LIBRARY DESTINATION lib
)

# Tread plate animation system (fused in from the former
# vl400_track_anim package). Installed as libvl400-track-visual-system.so,
# the library name referenced by the
# <plugin filename="vl400-track-visual-system"> block of urdf/vl400.xacro.
add_library(vl400-track-visual-system SHARED src/track_visual/TrackVisual.cc)
target_compile_features(vl400-track-visual-system PUBLIC cxx_std_17)
target_link_libraries(vl400-track-visual-system
  PRIVATE
    ${GZ_SIM_TARGET}
    ${GZ_PLUGIN_TARGET}
)

install(TARGETS vl400-track-visual-system
  LIBRARY DESTINATION lib
)

# Track controller: rugged_sim variant of gz::sim::systems::TrackController
# (gz-sim10 sources, Apache 2.0, see src/track_controller/TrackController.hh).
# Identical to the stock system while driving, but it leaves track contacts
# untouched when the commanded velocity is zero - the stock per-step friction
# direction override jitters on triangle-mesh terrain and shows up as
# broadband IMU vibration at rest. Installed as
# librugged_sim-track-controller-system.so, referenced by the
# <plugin filename="rugged_sim-track-controller-system"> blocks of
# urdf/bunker.xacro and urdf/vl400.xacro.
add_library(rugged_sim-track-controller-system SHARED
  src/track_controller/TrackController.cc)
target_compile_features(rugged_sim-track-controller-system PUBLIC cxx_std_17)
target_link_libraries(rugged_sim-track-controller-system
  PRIVATE
    ${GZ_SIM_TARGET}
    ${GZ_MATH_TARGET}
    ${GZ_MSGS_TARGET}
    ${GZ_TRANSPORT_TARGET}
    ${GZ_PLUGIN_TARGET}
)

install(TARGETS rugged_sim-track-controller-system
  LIBRARY DESTINATION lib
)

# Fog-lidar interaction: model-attached system plugin inside the Fog
# Generator model (models/Fog Generator/model.sdf). Applies a Beer-Lambert
# smoke interaction model to lidar streams (LaserScan depth images and
# PointCloudPacked clouds) and republishes them on /fogged/* topics,
# pass-through while the emitter is off. Installed as
# libfog-lidar-effect-system.so.
add_library(fog-lidar-effect-system SHARED
  src/fog_effect/fog_model.cpp
  src/fog_effect/fog_lidar_effect.cc)
target_compile_features(fog-lidar-effect-system PUBLIC cxx_std_17)
target_include_directories(fog-lidar-effect-system PRIVATE include)
target_link_libraries(fog-lidar-effect-system
  PRIVATE
    rclcpp::rclcpp
    ament_index_cpp::ament_index_cpp
    ${GZ_SIM_TARGET}
    ${GZ_MATH_TARGET}
    ${GZ_MSGS_TARGET}
    ${GZ_TRANSPORT_TARGET}
    ${GZ_PLUGIN_TARGET}
)

install(TARGETS fog-lidar-effect-system
  LIBRARY DESTINATION lib
)
endif()

install(DIRECTORY
  launch
  worlds
  urdf
  meshes
  config
  models
  scan_patterns
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/magnetometer_for_simulation.py
  scripts/fog_emitter_command.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
