cmake_minimum_required(VERSION 3.8)
project(nav_executor)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Threads REQUIRED)
find_package(referee_msg REQUIRED)
find_package(yaml-cpp REQUIRED)
set(dependencies
  rclcpp
  map_server
  topology_global_planner
  minimum_jerk_smoother
  geometry_msgs
  nav_msgs
  std_msgs
  visualization_msgs
  std_srvs
  tf2
  tf2_geometry_msgs
  minco_controller
  rm_interfaces
)
foreach(dependency IN LISTS dependencies)
  find_package(${dependency} REQUIRED)
endforeach()

add_library(${PROJECT_NAME}_core
  src/recovery.cpp
  src/task_manager.cpp
  src/path_planner.cpp
  src/path_executor.cpp
  src/route_monitor.cpp
  src/path_collision.cpp
  src/connector_executor.cpp
)
target_compile_features(${PROJECT_NAME}_core PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_core ${dependencies})
target_link_libraries(${PROJECT_NAME}_core Threads::Threads)

add_executable(nav_executor_node src/nav_executor_node.cpp)
target_link_libraries(nav_executor_node ${PROJECT_NAME}_core)
target_link_libraries(nav_executor_node yaml-cpp)
ament_target_dependencies(nav_executor_node ${dependencies} ament_index_cpp referee_msg)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(${PROJECT_NAME}_core PRIVATE
    $<$<NOT:$<CONFIG:Debug>>:-O3>
    $<$<NOT:$<CONFIG:Debug>>:-DNDEBUG>
    -Wall -Wextra -Wpedantic)
  # 主程序也实例化头文件中的几何内核，避免未优化的弱符号覆盖共享库中的实现。
  target_compile_options(nav_executor_node PRIVATE
    $<$<NOT:$<CONFIG:Debug>>:-O3>
    $<$<NOT:$<CONFIG:Debug>>:-DNDEBUG>
    -Wall -Wextra -Wpedantic)
endif()

install(TARGETS ${PROJECT_NAME}_core nav_executor_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_dependencies(rclcpp geometry_msgs nav_msgs map_server topology_global_planner
  minco_controller visualization_msgs)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_rolling_and_monitor test/test_rolling_and_monitor.cpp)
  if(TARGET test_rolling_and_monitor)
    target_link_libraries(test_rolling_and_monitor ${PROJECT_NAME}_core)
    ament_target_dependencies(test_rolling_and_monitor ${dependencies})
  endif()
endif()

ament_package()
