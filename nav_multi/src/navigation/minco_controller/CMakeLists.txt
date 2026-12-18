cmake_minimum_required(VERSION 3.16)
project(minco_controller)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
set(dependencies rclcpp map_server geometry_msgs nav_msgs
  tf2 tf2_ros tf2_geometry_msgs)
foreach(dependency IN LISTS dependencies)
  find_package(${dependency} REQUIRED)
endforeach()

# Build the same qpOASES 3.2.2 sources supplied by upstream, unchanged.
file(GLOB qpoases_sources CONFIGURE_DEPENDS third_party/qpOASES/src/*.cpp)
add_library(minco_qpoases STATIC ${qpoases_sources})
set_target_properties(minco_qpoases PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(minco_qpoases SYSTEM PUBLIC third_party/qpOASES/include)
target_compile_definitions(minco_qpoases PRIVATE __NO_COPYRIGHT__ LINUX)

add_library(minco_mpc_solver SHARED src/mpc_solver.cpp src/path_trajectory.cpp)

target_compile_features(minco_mpc_solver PUBLIC cxx_std_17)

target_include_directories(minco_mpc_solver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_link_libraries(minco_mpc_solver PUBLIC Eigen3::Eigen PRIVATE minco_qpoases)

add_library(minco_controller SHARED src/minco_mpc_controller.cpp)

target_link_libraries(minco_controller minco_mpc_solver)

ament_target_dependencies(minco_controller ${dependencies})

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(minco_qpoases PRIVATE
    $<$<NOT:$<CONFIG:Debug>>:-O3>
    $<$<NOT:$<CONFIG:Debug>>:-DNDEBUG>)
  target_compile_options(minco_mpc_solver PRIVATE
    $<$<NOT:$<CONFIG:Debug>>:-O3>
    $<$<NOT:$<CONFIG:Debug>>:-DNDEBUG>
    -Wall -Wextra -Wpedantic)
  target_compile_options(minco_controller PRIVATE
    $<$<NOT:$<CONFIG:Debug>>:-O3>
    $<$<NOT:$<CONFIG:Debug>>:-DNDEBUG>
    -Wall -Wextra -Wpedantic)
endif()

install(TARGETS minco_mpc_solver minco_controller EXPORT minco_controller_targets
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/minco_controller DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})
install(FILES third_party/qpOASES/LICENSE third_party/qpOASES/LICENSE.txt
  DESTINATION share/${PROJECT_NAME}/third_party/qpOASES)

ament_export_targets(minco_controller_targets HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(Eigen3 ${dependencies})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_dynamic_safety test/test_dynamic_safety.cpp)
  if(TARGET test_dynamic_safety)
    target_link_libraries(test_dynamic_safety minco_mpc_solver)
    ament_target_dependencies(test_dynamic_safety ${dependencies})
  endif()
endif()

ament_package()
