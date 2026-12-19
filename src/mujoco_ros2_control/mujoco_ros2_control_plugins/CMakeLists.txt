cmake_minimum_required(VERSION 3.16)
project(mujoco_ros2_control_plugins)

find_package(ros2_control_cmake REQUIRED)
set_compiler_options()
export_windows_symbols()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(robot_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(glfw3 REQUIRED)
find_package(OpenGL REQUIRED COMPONENTS EGL)

# Attempt to link MuJoCo via the vendor package, if available
find_package(mujoco_vendor QUIET)
if(mujoco_vendor_FOUND)
  set(MUJOCO_LIB mujoco::mujoco)
  set(MUJOCO_INCLUDE_DIR ${mujoco_vendor_INCLUDE_DIRS})
else()
  # Fallback to system MuJoCo or other methods if needed
  message(FATAL_ERROR "mujoco_vendor not found!")
endif()

# The base is just a header, so we can setup an interface library for external consumers.
add_library(mujoco_ros2_control_plugins INTERFACE)
target_include_directories(mujoco_ros2_control_plugins INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(mujoco_ros2_control_plugins SYSTEM INTERFACE
  $<BUILD_INTERFACE:${MUJOCO_INCLUDE_DIR}>
)
target_link_libraries(mujoco_ros2_control_plugins INTERFACE
  ${MUJOCO_LIB}
  rclcpp::rclcpp
)

# Build the plugin library (all plugins compiled into one shared library)
add_library(mujoco_ros2_control_plugins_impl SHARED
  src/dog_elevation.cpp
  src/camera_plugin.cpp
)
target_link_libraries(mujoco_ros2_control_plugins_impl PUBLIC
  mujoco_ros2_control_plugins
  pluginlib::pluginlib
  ${robot_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_srvs_TARGETS}
  glfw
  OpenGL::EGL
  OpenGL::OpenGL
)

# Install the interface for external use
install(
  TARGETS mujoco_ros2_control_plugins
  EXPORT export_${PROJECT_NAME}
)

# And we don't care about exporting the impl
install(
  TARGETS mujoco_ros2_control_plugins_impl
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

# Install include directory
install(DIRECTORY include/
  DESTINATION include
)

# Export plugin description
pluginlib_export_plugin_description_file(mujoco_ros2_control_plugins mujoco_ros2_control_plugins.xml)

ament_export_include_directories(include)
ament_export_dependencies(mujoco_vendor rclcpp pluginlib ros2_control_cmake)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

# 每次扫描需要生成 20000 条射线，默认无构建类型时也优化该翻译单元。
set_source_files_properties(src/dog_elevation.cpp PROPERTIES COMPILE_OPTIONS "-O3")

ament_package()
