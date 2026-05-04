cmake_minimum_required(VERSION 3.5)
project(g1_controller)

# Default to C99 (matches Unitree example).
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++17 (we need it for the controller).
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# WORKAROUND: -O3/-O2 with -DNDEBUG (default in Release / RelWithDebInfo)
# breaks Unitree HG motor enable on hardware. Either the optimizer is
# eliminating effect-bearing code, or NDEBUG disables an assert() that has
# real side effects in the rclcpp / rosidl typesupport path. Strip both
# from every build type so colcon's default Release setting can't bring
# them back.
foreach(flag_var
    CMAKE_C_FLAGS_RELEASE CMAKE_C_FLAGS_RELWITHDEBINFO CMAKE_C_FLAGS_MINSIZEREL
    CMAKE_CXX_FLAGS_RELEASE CMAKE_CXX_FLAGS_RELWITHDEBINFO CMAKE_CXX_FLAGS_MINSIZEREL)
    string(REGEX REPLACE "-O[123s]" "" ${flag_var} "${${flag_var}}")
    string(REPLACE "-DNDEBUG" "" ${flag_var} "${${flag_var}}")
endforeach()

# Clarabel QP solver (built from ~/repos/Clarabel.cpp).
set(clarabel_LIB $ENV{HOME}/repos/Clarabel.cpp/rust_wrapper/target/release/libclarabel_c.so)
set(clarabel_INCLUDE_DIR $ENV{HOME}/repos/Clarabel.cpp/include)

include_directories(include include/common ${clarabel_INCLUDE_DIR})

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(unitree_hg REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(pinocchio REQUIRED)

# Sources shared across targets that need the full controller.
set(CONTROLLER_SOURCES
  src/robot_state.cpp
  src/gait_controller.cpp
  src/posik.cpp
  src/gravity_comp.cpp
  src/stage3_diagnostics.cpp
  src/joint_commands.cpp
  src/kinematics.cpp
  src/robot_dynamics.cpp
  src/whole_body_qp.cpp
  src/common/motor_crc_hg.cpp
)

# Main node executable.
add_executable(g1_controller_node src/g1_controller_node.cpp ${CONTROLLER_SOURCES})
target_compile_features(g1_controller_node PRIVATE cxx_std_20)
ament_target_dependencies(g1_controller_node
  rclcpp
  unitree_hg
  geometry_msgs
  ament_index_cpp
  pinocchio
)
target_include_directories(g1_controller_node PUBLIC ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(g1_controller_node ${clarabel_LIB})
# Embed the Clarabel directory in the install RPATH so libclarabel_c.so
# resolves at runtime without needing LD_LIBRARY_PATH.
set_target_properties(g1_controller_node PROPERTIES
  INSTALL_RPATH "$ENV{HOME}/repos/Clarabel.cpp/rust_wrapper/target/release"
  INSTALL_RPATH_USE_LINK_PATH TRUE)

install(TARGETS g1_controller_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config config_29dof
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
