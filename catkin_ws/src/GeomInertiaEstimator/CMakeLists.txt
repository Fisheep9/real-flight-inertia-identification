# GPL-3.0-or-later. Derived from arplaboratory/GeomInertiaEstimator.
cmake_minimum_required(VERSION 3.0.2)
project(geom_inertia_estimator)

add_compile_options(-O3 -std=c++11)

find_package(Eigen3 REQUIRED)
find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  mavros_msgs
  message_generation
  nav_msgs
  roscpp
  sensor_msgs
  std_msgs
)

add_message_files(
  FILES
  MotorRPM.msg
  ParameterEstimates.msg
)

generate_messages(
  DEPENDENCIES
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS geometry_msgs mavros_msgs message_runtime nav_msgs roscpp sensor_msgs std_msgs
  DEPENDS EIGEN3
)

include_directories(
  include/geom_inertia_estimator
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

set(ESTIMATOR_SOURCES
  src/geom_inertia_estimator.cpp
  src/v_tools.cpp
  include/geom_inertia_estimator/calc_EKF_F_optimized/calc_EKF_F_optimized.cpp
  include/geom_inertia_estimator/calc_EKF_F_optimized/rt_nonfinite.cpp
  include/geom_inertia_estimator/calc_EKF_F_optimized/rtGetInf.cpp
  include/geom_inertia_estimator/calc_EKF_F_optimized/rtGetNaN.cpp
  include/geom_inertia_estimator/calc_EKF_F_optimized/sign.cpp
  include/geom_inertia_estimator/calc_EKF_F_optimized/sqrt.cpp
  include/geom_inertia_estimator/calc_EKF_H_imu_optimized_simple/calc_EKF_H_imu_optimized_simple.cpp
  include/geom_inertia_estimator/calc_EKF_H_odom_optimized_simple/calc_EKF_H_odom_optimized_simple.cpp
)

add_library(geom_inertia_estimator_lib ${ESTIMATOR_SOURCES})
add_dependencies(geom_inertia_estimator_lib ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(geom_inertia_estimator_lib ${catkin_LIBRARIES})

add_executable(geom_inertia_estimator src/geom_inertia_estimator_node.cpp)
add_dependencies(geom_inertia_estimator ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(geom_inertia_estimator geom_inertia_estimator_lib ${catkin_LIBRARIES})
