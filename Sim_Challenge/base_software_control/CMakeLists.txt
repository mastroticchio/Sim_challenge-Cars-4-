cmake_minimum_required(VERSION 3.8)
project(base_software_control)

# v4.4: optimisation comes from the build type (Release by default), not from a forced -O3 that also
# overrode Debug builds and left NDEBUG unset (Eigen asserts active in the MPC hot path).
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

find_package(rclcpp      REQUIRED)
find_package(custom_msgs REQUIRED)
find_package(Eigen3      REQUIRED)
find_package(Threads     REQUIRED)   # std::thread (async speed-profile worker)

set(PACKAGE_LIB base_software_control)

# Controller library (node + racing controller + MPC), compiled once.
ament_auto_add_library(${PACKAGE_LIB} SHARED
  src/control_node.cpp
  src/racing_controller.cpp
  src/lateral_mpc.cpp
)
target_include_directories(${PACKAGE_LIB} SYSTEM PUBLIC ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(${PACKAGE_LIB} Threads::Threads)

# Executable used by the launch file: links the library above (no second compilation of the sources).
# ament_auto_add_executable links the package libraries automatically and is installed by ament_auto_package.
ament_auto_add_executable(control_exe
  src/control_executor.cpp
)

if(DEFINED ENV{CAR_NAME})
  set(CAR_NAME $ENV{CAR_NAME})
endif()

# Install param/ and launch/ without editor backups and Windows Zone.Identifier streams.
install(DIRECTORY param launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "*.bak" EXCLUDE
  PATTERN "*:Zone.Identifier" EXCLUDE
)

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
