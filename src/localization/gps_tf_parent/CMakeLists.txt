set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

cmake_minimum_required(VERSION 3.8)
project(gps_tf_parent)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)

if(CMAKE_BUILD_TYPE MATCHES "Debug")
    message(WARNING "Debug build")
    set(CMAKE_CXX_FLAGS "-O0 -pg -ggdb -fPIC")
else()
    message(STATUS "Release build")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++17 -O3 -w")
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

# find_package(Ceres)
# find_package(OpenCV)
# find_package(OpenMP)
# find_package(PCL)
find_package(Boost REQUIRED COMPONENTS ALL)
find_package(Eigen3 REQUIRED)

# find_package(pcl_conversions REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(message_filters REQUIRED)
find_package(phx_dyncfg_manager REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(rosidl_default_generators REQUIRED)
# ==================================================
# GeographicLib setup
list(APPEND CMAKE_MODULE_PATH "/usr/share/cmake/geographiclib/")
find_package(GeographicLib REQUIRED)
# We want to use the static library for libgeographic, but it doesn't seem to
# find it for us, so substitute it here
string(REGEX REPLACE "[.]so[^\\/\\s]*$" ".a" _geographiclib_static ${GeographicLib_LIBRARIES})
if(EXISTS "${_geographiclib_static}")
  set(GeographicLib_LIBRARIES ${_geographiclib_static})
endif()

# ==================================================
#if(OPENMP_FOUND)
#    set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
#    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
#endif()
rosidl_generate_interfaces(${PROJECT_NAME}_interfaces
    "srv/SetInitialHeading.srv"
    DEPENDENCIES std_msgs builtin_interfaces
    LIBRARY_NAME ${PROJECT_NAME}
    )
include_directories(
  include
  ${Boost_INCLUDE_DIRS}
  ${GeographicLib_INCLUDE_DIRS}
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp>
 # $<INSTALL_INTERFACE:include>
  )

add_executable(
    ${PROJECT_NAME}
    src/main.cpp
    src/gps_tf_parent.cpp
)
ament_target_dependencies(
    ${PROJECT_NAME}
    std_srvs
    geometry_msgs
    nav_msgs
    rclcpp
    sensor_msgs
    std_msgs
    visualization_msgs
    tf2
    tf2_eigen
    tf2_geometry_msgs
    tf2_ros
    message_filters
    phx_dyncfg_manager
    diagnostic_updater
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME}_interfaces "rosidl_typesupport_cpp")
target_link_libraries(
    ${PROJECT_NAME}
    ${Boost_LIBRARIES}
    Eigen3::Eigen
    ${GeographicLib_LIBRARIES}
    "${cpp_typesupport_target}"
)
#rosidl_get_typesupport_target(cpp_typesupport_target "${PROJECT_NAME}" "rosidl_typesupport_cpp")
#target_link_libraries(${PROJECT_NAME} "${cpp_typesupport_target}")

#if(OPENMP_FOUND)
#    if(TARGET OpenMP::OpenMP_CXX)
#        target_link_libraries(gps_tf_parent OpenMP::OpenMP_CXX)
#    endif()
#endif()

install(TARGETS ${PROJECT_NAME} DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}/)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME}/)
install(DIRECTORY srv DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
    find_package(ament_lint_auto REQUIRED)

    # the following line skips the linter which checks for copyrights comment
    # the line when a copyright and license is added to all source files
    set(ament_cmake_copyright_FOUND TRUE)

    # the following line skips cpplint (only works in a git repo) comment the
    # line when this package is in a git repo and when a copyright and license
    # is added to all source files
    set(ament_cmake_cpplint_FOUND TRUE)

    ament_lint_auto_find_test_dependencies()
endif()

ament_export_dependencies(rosidl_default_runtime)

ament_package()
