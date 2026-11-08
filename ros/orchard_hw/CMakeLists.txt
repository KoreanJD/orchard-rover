cmake_minimum_required(VERSION 3.16)
project(orchard_hw LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# ROS 의존 없는 핵심 (코덱, 금지 구역, 버스, 링크) — 단위 시험이 ROS 없이 링크한다
add_library(orchard_hw_core STATIC src/codec.cpp src/keep_out.cpp src/can_bus.cpp src/link.cpp)
target_include_directories(orchard_hw_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
set_target_properties(orchard_hw_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(orchard_hw SHARED src/orchard_system.cpp)
target_link_libraries(orchard_hw PUBLIC orchard_hw_core
  hardware_interface::hardware_interface pluginlib::pluginlib rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle)

pluginlib_export_plugin_description_file(hardware_interface orchard_hw.xml)

# controller_manager 없이 수명 주기·100 Hz 를 재는 시험 실행 파일
find_package(lifecycle_msgs REQUIRED)
add_executable(orchard_hw_bench src/bench.cpp)
target_link_libraries(orchard_hw_bench orchard_hw ${lifecycle_msgs_TARGETS})

install(DIRECTORY include/ DESTINATION include)
install(TARGETS orchard_hw orchard_hw_core EXPORT export_orchard_hw
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS orchard_hw_bench DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  set(TEST_DATA_DIR ${CMAKE_CURRENT_SOURCE_DIR}/test/data)
  foreach(t test_codec test_keep_out test_link)
    ament_add_gtest(${t} test/${t}.cpp)
    target_link_libraries(${t} orchard_hw_core)
    target_compile_definitions(${t} PRIVATE TEST_DATA_DIR="${TEST_DATA_DIR}")
  endforeach()
endif()

ament_export_targets(export_orchard_hw HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)
ament_package()
