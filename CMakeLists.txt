cmake_minimum_required(VERSION 3.16)
project(planning_control VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(PkgConfig REQUIRED)
pkg_check_modules(IPOPT REQUIRED IMPORTED_TARGET ipopt)
pkg_check_modules(OMPL REQUIRED IMPORTED_TARGET ompl)
find_package(Eigen3 REQUIRED)

add_library(planning_control
  planning/self/hybrid_a_star/src/hybrid_a_star.cpp
  planning/self/trajectory_smooth/src/trajectory_optimizer.cpp
  planning/tpckc/src/scene.cpp
  planning/tpckc/hybrid_a_star/src/hybrid_a_star.cpp
  planning/tpckc/trajectory_smooth/src/warm_start.cpp
  planning/tpckc/trajectory_smooth/src/optimization_problem.cpp
  planning/tpckc/trajectory_smooth/src/trajectory_optimizer.cpp
  planning/h_obca/src/scene.cpp
  planning/h_obca/hybrid_a_star/src/hybrid_a_star.cpp
  planning/h_obca/hybrid_a_star/src/reeds_shepp.cpp
  planning/h_obca/trajectory_smooth/src/dual_certificate.cpp
  planning/h_obca/trajectory_smooth/src/warm_start.cpp
  planning/h_obca/trajectory_smooth/src/obca_problem.cpp
  planning/h_obca/trajectory_smooth/src/trajectory_optimizer.cpp
  planning/tdr_obca/src/scene.cpp
  planning/tdr_obca/hybrid_a_star/src/hybrid_a_star.cpp
  planning/tdr_obca/hybrid_a_star/src/reeds_shepp.cpp
  planning/tdr_obca/trajectory_smooth/src/dual_certificate.cpp
  planning/tdr_obca/trajectory_smooth/src/warm_start.cpp
  planning/tdr_obca/trajectory_smooth/src/obca_problem.cpp
  planning/tdr_obca/trajectory_smooth/src/trajectory_optimizer.cpp
  control/src/paper_nmpc.cpp)
target_include_directories(planning_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/planning/self/hybrid_a_star/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/planning/self/trajectory_smooth/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/planning/tpckc/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/planning/tpckc/hybrid_a_star/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/planning/tpckc/trajectory_smooth/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/planning/h_obca/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/planning/h_obca/hybrid_a_star/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/planning/h_obca/trajectory_smooth/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/planning/tdr_obca/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/planning/tdr_obca/hybrid_a_star/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/planning/tdr_obca/trajectory_smooth/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/control/include>)
target_link_libraries(planning_control PUBLIC
  Eigen3::Eigen PkgConfig::IPOPT PkgConfig::OMPL adolc)
target_compile_options(planning_control PRIVATE -Wall -Wextra -Wpedantic)

add_library(planning_self_h_obca
  planning/self_h_obca/src/parking_planner.cpp
  planning/self_h_obca/src/scene.cpp
  planning/self_h_obca/src/geometry.cpp
  planning/self_h_obca/src/replay.cpp
  planning/self_h_obca/hybrid_a_star/src/hybrid_a_star.cpp
  planning/self_h_obca/hybrid_a_star/src/reeds_shepp.cpp
  planning/self_h_obca/trajectory_smooth/src/dual_certificate.cpp
  planning/self_h_obca/trajectory_smooth/src/warm_start.cpp
  planning/self_h_obca/trajectory_smooth/src/temporal_profile.cpp
  planning/self_h_obca/trajectory_smooth/src/segmented_warm_start.cpp
  planning/self_h_obca/trajectory_smooth/src/obca_problem.cpp
  planning/self_h_obca/trajectory_smooth/src/cumulative_obstacles.cpp
  planning/self_h_obca/trajectory_smooth/src/mesh_refinement.cpp
  planning/self_h_obca/trajectory_smooth/src/trajectory_optimizer.cpp)
target_include_directories(planning_self_h_obca PUBLIC
  include
  planning/self_h_obca/include
  planning/self_h_obca/hybrid_a_star/include
  planning/self_h_obca/trajectory_smooth/include)
target_link_libraries(planning_self_h_obca PUBLIC Eigen3::Eigen PkgConfig::IPOPT)
target_compile_options(planning_self_h_obca PRIVATE -Wall -Wextra -Wpedantic)

find_package(Threads REQUIRED)
add_library(planning_control_tracking
  control/src/artificial_reference_nmpc.cpp
  control/src/parking_tracking_controller.cpp
  control/src/reference_manager.cpp
  control/src/safety_supervisor.cpp
  control/src/vehicle_model.cpp)
target_include_directories(planning_control_tracking PUBLIC control/include)
target_link_libraries(planning_control_tracking PUBLIC planning_self_h_obca PRIVATE Threads::Threads)
target_compile_options(planning_control_tracking PRIVATE -Wall -Wextra -Wpedantic)

add_library(planning_liom
  planning/liom/hybrid_a_star/src/hybrid_a_star.cpp
  planning/liom/trajectory_smooth/src/trajectory_optimizer.cpp)
target_include_directories(planning_liom PUBLIC
  include
  planning/liom/include
  planning/liom/hybrid_a_star/include
  planning/liom/trajectory_smooth/include)
target_link_libraries(planning_liom PUBLIC PkgConfig::IPOPT PkgConfig::OMPL adolc)
target_compile_options(planning_liom PRIVATE -Wall -Wextra -Wpedantic)

add_executable(parking_planner_demo examples/parking_planner_demo.cpp)
target_link_libraries(parking_planner_demo PRIVATE planning_control)

add_executable(parking_benchmark examples/parking_benchmark.cpp)
target_link_libraries(parking_benchmark PRIVATE planning_control)

add_executable(self_h_obca_benchmark examples/self_h_obca_benchmark.cpp)
target_link_libraries(self_h_obca_benchmark PRIVATE planning_self_h_obca planning_control)

add_executable(artificial_reference_nmpc_benchmark
  control/benchmark/artificial_reference_nmpc_benchmark.cpp)
target_link_libraries(artificial_reference_nmpc_benchmark PRIVATE
  planning_control_tracking planning_control)

include(CTest)
if(BUILD_TESTING)
  add_executable(parking_tracking_tests control/tests/parking_tracking_tests.cpp)
  target_link_libraries(parking_tracking_tests PRIVATE planning_control_tracking)
  add_test(NAME parking_tracking_tests COMMAND parking_tracking_tests)
  add_executable(planning_control_tests tests/planning_control_tests.cpp)
  target_link_libraries(planning_control_tests PRIVATE planning_control)
  add_test(NAME planning_control_tests COMMAND planning_control_tests)

  add_executable(tpckc_tests tests/tpckc_tests.cpp)
  target_link_libraries(tpckc_tests PRIVATE planning_control)
  add_test(NAME tpckc_tests COMMAND tpckc_tests)

  add_executable(hobca_tests tests/hobca_tests.cpp)
  target_link_libraries(hobca_tests PRIVATE planning_control)
  add_test(NAME hobca_tests COMMAND hobca_tests)

  add_executable(tdr_obca_tests tests/tdr_obca_tests.cpp)
  target_link_libraries(tdr_obca_tests PRIVATE planning_control)
  add_test(NAME tdr_obca_tests COMMAND tdr_obca_tests)

  add_executable(tpcap_planner_defaults_tests tests/tpcap_planner_defaults_tests.cpp)
  target_link_libraries(tpcap_planner_defaults_tests PRIVATE
    planning_control planning_liom planning_self_h_obca)
  add_test(NAME tpcap_planner_defaults_tests COMMAND tpcap_planner_defaults_tests)
  set_tests_properties(tpcap_planner_defaults_tests PROPERTIES
    ENVIRONMENT "OMP_NUM_THREADS=1;OPENBLAS_NUM_THREADS=1" TIMEOUT 25)

  add_executable(self_h_obca_improvement1_tests tests/self_h_obca_improvement1_tests.cpp)
  target_link_libraries(self_h_obca_improvement1_tests PRIVATE planning_self_h_obca)
  add_test(NAME self_h_obca_improvement1_tests COMMAND self_h_obca_improvement1_tests)
  add_executable(self_h_obca_improvement2_tests tests/self_h_obca_improvement2_tests.cpp)
  target_link_libraries(self_h_obca_improvement2_tests PRIVATE planning_self_h_obca)
  add_test(NAME self_h_obca_improvement2_tests COMMAND self_h_obca_improvement2_tests)
  add_executable(self_h_obca_improvement3_tests tests/self_h_obca_improvement3_tests.cpp)
  target_link_libraries(self_h_obca_improvement3_tests PRIVATE planning_self_h_obca)
  add_test(NAME self_h_obca_improvement3_tests COMMAND self_h_obca_improvement3_tests)
  add_executable(self_h_obca_improvement4_tests tests/self_h_obca_improvement4_tests.cpp)
  target_link_libraries(self_h_obca_improvement4_tests PRIVATE planning_self_h_obca)
  add_test(NAME self_h_obca_improvement4_tests COMMAND self_h_obca_improvement4_tests)
endif()
