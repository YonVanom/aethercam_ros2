cmake_minimum_required(VERSION 3.8)
project(aether_cam_driver)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

# libpcap has no CMake config package upstream; go through pkg-config, per the plan.
find_package(PkgConfig REQUIRED)
pkg_check_modules(PCAP REQUIRED libpcap)

# libjpeg-turbo for the optional raw-image decode path (publish_raw:=true). Same pkg-config
# approach as libpcap above.
pkg_check_modules(TURBOJPEG REQUIRED libturbojpeg)

# ---------------------------------------------------------------------------
# Library: every translation unit under src/ except main.cpp (the executable
# entry point) goes into the library, so tests can link against the same
# object code the node binary uses.
#
# NOTE: file(GLOB) does not automatically notice newly-added source files on
# an incremental build; re-run cmake (`touch CMakeLists.txt`, or a clean
# `colcon build`) after adding a new src/*.cpp so it gets picked up. This is a
# deliberate, documented tradeoff for a package whose source list changes
# often during initial implementation.
# ---------------------------------------------------------------------------
file(GLOB AETHER_CAM_DRIVER_LIB_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp")
list(FILTER AETHER_CAM_DRIVER_LIB_SOURCES EXCLUDE REGEX ".*/main\\.cpp$")

add_library(${PROJECT_NAME} ${AETHER_CAM_DRIVER_LIB_SOURCES})

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCAP_INCLUDE_DIRS}
)
target_compile_options(${PROJECT_NAME} PUBLIC ${PCAP_CFLAGS_OTHER})
target_link_libraries(${PROJECT_NAME} PUBLIC ${PCAP_LIBRARIES})
target_link_directories(${PROJECT_NAME} PUBLIC ${PCAP_LIBRARY_DIRS})

# turbojpeg is only used in aether_cam_node.cpp (the tjhandle is stored as void* in the header
# to avoid leaking the turbojpeg header into the public include path), so PRIVATE here.
target_include_directories(${PROJECT_NAME} PRIVATE ${TURBOJPEG_INCLUDE_DIRS})
target_compile_options(${PROJECT_NAME} PRIVATE ${TURBOJPEG_CFLAGS_OTHER})
target_link_libraries(${PROJECT_NAME} PRIVATE ${TURBOJPEG_LIBRARIES})
target_link_directories(${PROJECT_NAME} PRIVATE ${TURBOJPEG_LIBRARY_DIRS})

ament_target_dependencies(${PROJECT_NAME} PUBLIC rclcpp sensor_msgs)

# ---------------------------------------------------------------------------
# Executable
# ---------------------------------------------------------------------------
add_executable(${PROJECT_NAME}_node src/main.cpp)
target_link_libraries(${PROJECT_NAME}_node PRIVATE ${PROJECT_NAME})

# ---------------------------------------------------------------------------
# Install
#
# NOTE: scripts/apply_setcap.sh is intentionally NOT installed here -- per the
# plan's Privilege Plan, it needs root and must be run manually against the
# real (setcap-able) binary after every rebuild; folding it into `install()`
# would break a plain, unprivileged `colcon build`.
# ---------------------------------------------------------------------------
install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  TARGETS ${PROJECT_NAME}_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

# Python helper script for timestamp diagnostics. Installed to lib/${PROJECT_NAME}/
# so it's available via `ros2 run aether_cam_driver check_timestamps.py`.
install(
  PROGRAMS scripts/check_timestamps.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(rclcpp sensor_msgs)

# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Uses the ament_lint_auto/ament_lint_common test_depends declared in package.xml.
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)

  # Header parse/validate coverage: literal byte fixtures lifted from video.pcap.
  ament_add_gtest(test_avtp_frame test/test_avtp_frame.cpp)
  target_link_libraries(test_avtp_frame ${PROJECT_NAME})

  # Synthetic resync/watchdog/EOI-boundary/src-mac-mismatch coverage (the sample
  # captures have zero natural packet loss, so this can't be exercised from them).
  ament_add_gtest(test_jpeg_reassembler test/test_jpeg_reassembler.cpp)
  target_link_libraries(test_jpeg_reassembler ${PROJECT_NAME})

  # Management-protocol envelope parse/build and status ping ACK, with fixtures lifted from the
  # sample captures (no sockets).
  ament_add_gtest(test_camera_status_listener test/test_camera_status_listener.cpp)
  target_link_libraries(test_camera_status_listener ${PROJECT_NAME})
endif()

ament_package()
