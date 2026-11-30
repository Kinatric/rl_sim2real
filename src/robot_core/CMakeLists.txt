cmake_minimum_required(VERSION 3.16)
project(robot_core)
find_package(ament_cmake REQUIRED)
add_library(robot_core INTERFACE)
target_compile_features(robot_core INTERFACE cxx_std_17)
target_include_directories(robot_core INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/robot_core/fsm>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/robot_core/logger>
  $<INSTALL_INTERFACE:include>
  $<INSTALL_INTERFACE:include/robot_core/fsm>
  $<INSTALL_INTERFACE:include/robot_core/logger>)
install(TARGETS robot_core EXPORT robot_core_export)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(robot_core_export)
if(BUILD_TESTING)
  enable_testing()
  add_executable(hardware_contract_test test/hardware_contract_test.cpp)
  target_link_libraries(hardware_contract_test robot_core)
  add_test(NAME hardware_contract_test COMMAND hardware_contract_test)
endif()
install(FILES COPYING LICENSING.md THIRD_PARTY_NOTICES.md DESTINATION share/${PROJECT_NAME})
install(DIRECTORY licenses DESTINATION share/${PROJECT_NAME})
ament_package()
