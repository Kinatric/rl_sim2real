cmake_minimum_required(VERSION 3.16)
project(d2_deploy)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)
find_package(ament_cmake REQUIRED)
find_package(robot_core REQUIRED)
find_package(robstride_can REQUIRED)
find_package(atom_imu REQUIRED)
find_package(Threads REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
get_filename_component(WORKSPACE_SOURCE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
include("${WORKSPACE_SOURCE_ROOT}/library/cmake/Ruckig.cmake")
set(ONNX_RUNTIME_DIR "${WORKSPACE_SOURCE_ROOT}/library/inference_runtime/onnxruntime" CACHE PATH "ONNX Runtime")
find_path(ONNX_RUNTIME_INCLUDE onnxruntime_cxx_api.h PATHS "${ONNX_RUNTIME_DIR}/include" NO_DEFAULT_PATH REQUIRED)
find_library(ONNX_RUNTIME_LIBRARY NAMES onnxruntime PATHS "${ONNX_RUNTIME_DIR}/lib" NO_DEFAULT_PATH REQUIRED)
set(ATOM_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../atom_imu")

function(d2_target target)
  target_include_directories(${target} PRIVATE include ${ATOM_DIR}/include)
  target_link_libraries(${target} PRIVATE ruckig::ruckig robot_core::robot_core robstride_can::robstride_protocol yaml-cpp Threads::Threads)
endfunction()
function(onnx_target target)
  target_include_directories(${target} PRIVATE ${ONNX_RUNTIME_INCLUDE})
  target_link_libraries(${target} PRIVATE ${ONNX_RUNTIME_LIBRARY} OpenSSL::Crypto)
  set_target_properties(${target} PROPERTIES BUILD_RPATH "${ONNX_RUNTIME_DIR}/lib" INSTALL_RPATH "${ONNX_RUNTIME_DIR}/lib")
endfunction()

add_library(d2_ros STATIC src/ros_interface.cpp)
target_include_directories(d2_ros PUBLIC include)
target_link_libraries(d2_ros PUBLIC ruckig::ruckig robstride_can::robstride_protocol Threads::Threads)
ament_target_dependencies(d2_ros PUBLIC rclcpp geometry_msgs sensor_msgs diagnostic_msgs)

add_executable(rl_real_d2_stand src/rl_real_d2_stand.cpp)
d2_target(rl_real_d2_stand)
target_link_libraries(rl_real_d2_stand PRIVATE atom_imu::atom_protocol d2_ros)
add_executable(rl_real_d2 src/rl_real_d2.cpp)
d2_target(rl_real_d2)
target_link_libraries(rl_real_d2 PRIVATE atom_imu::atom_protocol d2_ros)
onnx_target(rl_real_d2)
add_executable(imu_readonly_probe src/imu_readonly_probe.cpp)
d2_target(imu_readonly_probe)
target_link_libraries(imu_readonly_probe PRIVATE atom_imu::atom_protocol)

add_executable(d2_literadio4_preview src/literadio4_preview.cpp)
target_include_directories(d2_literadio4_preview PRIVATE include)
target_link_libraries(d2_literadio4_preview PRIVATE Threads::Threads ruckig::ruckig)

if(BUILD_TESTING)
  enable_testing()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_executable(d2_legacy_policy_regression tests/legacy_policy_regression.cpp)
  d2_target(d2_legacy_policy_regression)
  onnx_target(d2_legacy_policy_regression)
  add_test(NAME d2_active_policy_regression COMMAND d2_legacy_policy_regression
    ${WORKSPACE_SOURCE_ROOT}/policy/d2_active ${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/active_legacy.f32)
  add_executable(d2_policy_timing tests/policy_timing.cpp)
  d2_target(d2_policy_timing)
  onnx_target(d2_policy_timing)
  # Long qualification is explicit: d2_policy_timing BUNDLE 600 (software only).
  foreach(policy d2_active)
    add_test(NAME xbox_${policy} COMMAND ${Python3_EXECUTABLE} -B
      ${CMAKE_CURRENT_SOURCE_DIR}/tests/xbox_policy_integration.py
      --source ${WORKSPACE_SOURCE_ROOT} --bin-dir $<TARGET_FILE_DIR:rl_real_d2>
      --policy-bundle ${WORKSPACE_SOURCE_ROOT}/policy/${policy}
      --output ${CMAKE_CURRENT_BINARY_DIR}/xbox-${policy})
    set_tests_properties(xbox_${policy} PROPERTIES TIMEOUT 120 RUN_SERIAL TRUE)
    foreach(flow adaptive_stand bidir_lie)
      add_test(NAME ${flow}_${policy} COMMAND ${Python3_EXECUTABLE} -B
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/${flow}_integration.py
        --source ${WORKSPACE_SOURCE_ROOT} --rl $<TARGET_FILE:rl_real_d2> --stand $<TARGET_FILE:rl_real_d2_stand>
        --motion-config ${CMAKE_CURRENT_SOURCE_DIR}/config/d2_motion_v1.yaml
        --policy-bundle ${WORKSPACE_SOURCE_ROOT}/policy/${policy}
        --output ${CMAKE_CURRENT_BINARY_DIR}/${flow}-${policy})
      set_tests_properties(${flow}_${policy} PROPERTIES TIMEOUT 240 RUN_SERIAL TRUE)
    endforeach()
  endforeach()
  add_test(NAME literadio4_active COMMAND ${Python3_EXECUTABLE} -B
    ${WORKSPACE_SOURCE_ROOT}/scripts/test_literadio4_integration.py
    --source ${WORKSPACE_SOURCE_ROOT} --bin-dir $<TARGET_FILE_DIR:rl_real_d2>
    --policy-bundle ${WORKSPACE_SOURCE_ROOT}/policy/d2_active
    --output ${CMAKE_CURRENT_BINARY_DIR}/literadio4-active)
  add_test(NAME battery_active COMMAND ${Python3_EXECUTABLE} -B
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/battery_integration.py
    --source ${WORKSPACE_SOURCE_ROOT} --bin-dir $<TARGET_FILE_DIR:rl_real_d2>
    --motion-config ${CMAKE_CURRENT_SOURCE_DIR}/config/d2_motion_v1.yaml
    --policy-bundle ${WORKSPACE_SOURCE_ROOT}/policy/d2_active
    --output ${CMAKE_CURRENT_BINARY_DIR}/battery-active)
  set_tests_properties(literadio4_active battery_active PROPERTIES TIMEOUT 360 RUN_SERIAL TRUE)
  add_executable(d2_adaptive_lie_test tests/adaptive_lie_test.cpp)
  d2_target(d2_adaptive_lie_test)
  onnx_target(d2_adaptive_lie_test)
  add_test(NAME d2_adaptive_lie_test COMMAND d2_adaptive_lie_test
    ${CMAKE_CURRENT_SOURCE_DIR}/config/hardware_rl31500.yaml ${CMAKE_CURRENT_SOURCE_DIR}/config/d2_mujoco.yaml)
  add_executable(d2_lie_estimate_optional_test tests/lie_estimate_optional_test.cpp)
  d2_target(d2_lie_estimate_optional_test)
  onnx_target(d2_lie_estimate_optional_test)
  add_test(NAME d2_lie_estimate_optional_test COMMAND d2_lie_estimate_optional_test
    ${CMAKE_CURRENT_SOURCE_DIR}/config/d2_motion_v1.yaml
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/lie_uncertain_20261014.txt)
  add_executable(d2_stop_confirmation_test tests/stop_confirmation_test.cpp)
  d2_target(d2_stop_confirmation_test)
  add_test(NAME d2_stop_confirmation_test COMMAND d2_stop_confirmation_test)
  set_tests_properties(d2_stop_confirmation_test PROPERTIES TIMEOUT 10)
  # Manual, explicitly gated STOP-only hardware probe; never registered in CTest.
  add_executable(d2_stop_only_probe tests/stop_only_probe.cpp)
  d2_target(d2_stop_only_probe)
  target_link_libraries(d2_stop_only_probe PRIVATE atom_imu::atom_protocol)
  add_executable(d2_startup_feedback_test tests/startup_feedback_test.cpp)
  d2_target(d2_startup_feedback_test)
  add_test(NAME d2_startup_feedback_test COMMAND d2_startup_feedback_test)
  set_tests_properties(d2_startup_feedback_test PROPERTIES TIMEOUT 10)
  add_executable(d2_enable_confirmation_test tests/enable_confirmation_test.cpp)
  d2_target(d2_enable_confirmation_test)
  add_test(NAME d2_enable_confirmation_test COMMAND d2_enable_confirmation_test)
  set_tests_properties(d2_enable_confirmation_test PROPERTIES TIMEOUT 10)
  add_executable(d2_terminal_output_test tests/terminal_output_test.cpp)
  target_include_directories(d2_terminal_output_test PRIVATE include)
  target_link_libraries(d2_terminal_output_test PRIVATE Threads::Threads)
  add_test(NAME d2_terminal_output_test COMMAND d2_terminal_output_test)
  set_tests_properties(d2_terminal_output_test PROPERTIES TIMEOUT 10)
  add_executable(d2_select_exit_test tests/select_exit_test.cpp)
  d2_target(d2_select_exit_test)
  add_test(NAME d2_select_exit_test COMMAND d2_select_exit_test)
  add_executable(d2_battery_guard_test tests/battery_guard_test.cpp)
  d2_target(d2_battery_guard_test)
  add_test(NAME d2_battery_guard_test COMMAND d2_battery_guard_test)
  add_test(NAME d2_battery_integration COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/battery_integration.py
    --source ${WORKSPACE_SOURCE_ROOT} --bin-dir $<TARGET_FILE_DIR:rl_real_d2>
    --output ${CMAKE_CURRENT_BINARY_DIR}/battery-integration)
  set_tests_properties(d2_battery_integration PROPERTIES TIMEOUT 360 RUN_SERIAL TRUE
    ENVIRONMENT "ROS_DOMAIN_ID=188;ROS_LOCALHOST_ONLY=1;OMP_NUM_THREADS=1;OPENBLAS_NUM_THREADS=1")
  add_test(NAME d2_adaptive_exit_integration COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/adaptive_exit_integration.py
    --source ${WORKSPACE_SOURCE_ROOT} --bin-dir $<TARGET_FILE_DIR:rl_real_d2>
    --output ${CMAKE_CURRENT_BINARY_DIR}/adaptive-exit-integration)
  set_tests_properties(d2_adaptive_exit_integration PROPERTIES TIMEOUT 120 RUN_SERIAL TRUE)
  add_test(NAME d2_simple_lie_integration COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/simple_lie_integration.py
    --source ${WORKSPACE_SOURCE_ROOT} --binary $<TARGET_FILE:rl_real_d2_stand>
    --output ${CMAKE_CURRENT_BINARY_DIR}/simple-lie-integration)
  set_tests_properties(d2_simple_lie_integration PROPERTIES TIMEOUT 100 RUN_SERIAL TRUE)
  add_executable(d2_literadio4_test tests/literadio4_test.cpp)
  target_include_directories(d2_literadio4_test PRIVATE include)
  target_link_libraries(d2_literadio4_test PRIVATE Threads::Threads ruckig::ruckig)
  add_test(NAME d2_literadio4_test COMMAND d2_literadio4_test)
  add_library(joystick_fixture SHARED tests/gamepad_fixture.cpp)
  target_link_libraries(joystick_fixture PRIVATE Threads::Threads ${CMAKE_DL_LIBS})
  add_executable(joystick_reader_test tests/joystick_reader_test.cpp)
  target_include_directories(joystick_reader_test PRIVATE include)
  target_link_libraries(joystick_reader_test PRIVATE Threads::Threads ruckig::ruckig)
  add_test(NAME joystick_reader COMMAND ${CMAKE_COMMAND} -E env
    "LD_PRELOAD=$<TARGET_FILE:joystick_fixture>" $<TARGET_FILE:joystick_reader_test> --simulate)
  set_tests_properties(joystick_reader PROPERTIES TIMEOUT 15)
  add_executable(literadio4_reader_test tests/literadio4_reader_test.cpp)
  target_include_directories(literadio4_reader_test PRIVATE include)
  target_link_libraries(literadio4_reader_test PRIVATE Threads::Threads ruckig::ruckig)
  add_test(NAME literadio4_reader COMMAND ${CMAKE_COMMAND} -E env
    "LD_PRELOAD=$<TARGET_FILE:joystick_fixture>" $<TARGET_FILE:literadio4_reader_test> --simulate)
  set_tests_properties(literadio4_reader PROPERTIES TIMEOUT 15)
  add_test(NAME literadio4_launcher COMMAND ${Python3_EXECUTABLE} -B ${WORKSPACE_SOURCE_ROOT}/scripts/test_literadio4.py)
  add_test(NAME xbox_launcher COMMAND ${Python3_EXECUTABLE} -B ${WORKSPACE_SOURCE_ROOT}/scripts/test_select_d2_launcher.py)
  add_test(NAME auto_joystick_launcher COMMAND ${Python3_EXECUTABLE} -B ${WORKSPACE_SOURCE_ROOT}/scripts/test_auto_joystick_launcher.py)
  add_test(NAME literadio4_integration COMMAND ${Python3_EXECUTABLE} -B
    ${WORKSPACE_SOURCE_ROOT}/scripts/test_literadio4_integration.py
    --source ${WORKSPACE_SOURCE_ROOT} --bin-dir $<TARGET_FILE_DIR:rl_real_d2>
    --output ${CMAKE_CURRENT_BINARY_DIR}/literadio4-integration)
  set_tests_properties(literadio4_integration PROPERTIES TIMEOUT 360 RUN_SERIAL TRUE)

  add_executable(d2_velocity_control_test tests/velocity_control_test.cpp)
  target_include_directories(d2_velocity_control_test PRIVATE include)
  target_link_libraries(d2_velocity_control_test PRIVATE Threads::Threads ruckig::ruckig)
  add_test(NAME d2_velocity_control_test COMMAND d2_velocity_control_test)
  add_executable(d2_navigation_test tests/navigation_test.cpp)
  target_include_directories(d2_navigation_test PRIVATE include)
  target_link_libraries(d2_navigation_test PRIVATE ruckig::ruckig)
  add_executable(d2_ruckig_velocity_test tests/ruckig_velocity_test.cpp)
  target_include_directories(d2_ruckig_velocity_test PRIVATE include)
  target_link_libraries(d2_ruckig_velocity_test PRIVATE ruckig::ruckig Threads::Threads)
  add_test(NAME d2_ruckig_velocity_test COMMAND d2_ruckig_velocity_test)
  add_test(NAME d2_navigation_test COMMAND d2_navigation_test)
  add_executable(d2_gamepad_test tests/gamepad_test.cpp)
  target_include_directories(d2_gamepad_test PRIVATE include)
  target_link_libraries(d2_gamepad_test PRIVATE Threads::Threads ruckig::ruckig)
  add_test(NAME d2_gamepad_test COMMAND d2_gamepad_test)
  foreach(name core runtime position_alignment stand stand_no_imu rl31500 hardware_adapter rt_transport motor_diagnostics imu_health feedback_damping)
    add_executable(d2_${name}_test tests/${name}_test.cpp)
    d2_target(d2_${name}_test)
  endforeach()
  onnx_target(d2_rl31500_test)
  target_link_libraries(d2_imu_health_test PRIVATE atom_imu::atom_protocol util)
  add_test(NAME d2_rt_transport_test COMMAND d2_rt_transport_test ${CMAKE_CURRENT_SOURCE_DIR}/config/hardware_rl31500.yaml)
  add_test(NAME d2_motor_diagnostics_test COMMAND d2_motor_diagnostics_test)
  add_test(NAME d2_imu_health_test COMMAND d2_imu_health_test)
  set_tests_properties(d2_imu_health_test PROPERTIES TIMEOUT 10)
  add_executable(d2_imu_diagnostics_lifecycle_test tests/imu_diagnostics_lifecycle_test.cpp)
  d2_target(d2_imu_diagnostics_lifecycle_test)
  target_link_libraries(d2_imu_diagnostics_lifecycle_test PRIVATE atom_imu::atom_protocol util)
  target_link_options(d2_imu_diagnostics_lifecycle_test PRIVATE
    -Wl,--wrap=pthread_setaffinity_np,--wrap=pthread_setschedparam)
  add_test(NAME d2_imu_diagnostics_lifecycle_test COMMAND d2_imu_diagnostics_lifecycle_test)
  set_tests_properties(d2_imu_diagnostics_lifecycle_test PROPERTIES TIMEOUT 10)
  set_tests_properties(d2_rt_transport_test PROPERTIES TIMEOUT 10)
  add_test(NAME d2_stand_no_imu_test COMMAND d2_stand_no_imu_test ${CMAKE_CURRENT_SOURCE_DIR}/config/hardware_stand_test.yaml ${CMAKE_CURRENT_SOURCE_DIR}/config/hardware_rl31500.yaml)
  add_test(NAME d2_core_test COMMAND d2_core_test)
  add_test(NAME d2_runtime_test COMMAND d2_runtime_test)
  add_test(NAME d2_position_alignment_test COMMAND d2_position_alignment_test ${CMAKE_CURRENT_SOURCE_DIR}/config/hardware_stand_test.yaml)
  add_test(NAME d2_stand_test COMMAND d2_stand_test ${CMAKE_CURRENT_SOURCE_DIR}/config/stand_simulation.yaml ${CMAKE_CURRENT_SOURCE_DIR}/config/d2_mujoco.yaml ${CMAKE_CURRENT_SOURCE_DIR}/config/d2_mapping.yaml)
  add_test(NAME d2_rl31500_test COMMAND d2_rl31500_test ${WORKSPACE_SOURCE_ROOT}/policy/d2_active ${CMAKE_CURRENT_SOURCE_DIR}/config/hardware_rl31500.yaml ${CMAKE_CURRENT_SOURCE_DIR}/config/d2_mujoco.yaml ${CMAKE_CURRENT_SOURCE_DIR}/config/d2_mapping.yaml)
  add_test(NAME d2_rl_config_check COMMAND rl_real_d2 --config ${CMAKE_CURRENT_SOURCE_DIR}/config/hardware_rl31500.yaml --motion-config ${CMAKE_CURRENT_SOURCE_DIR}/config/d2_mujoco.yaml --mapping-config ${CMAKE_CURRENT_SOURCE_DIR}/config/d2_mapping.yaml --policy-bundle ${WORKSPACE_SOURCE_ROOT}/policy/d2_active --test --check-config)
  add_test(NAME d2_hardware_adapter_test COMMAND d2_hardware_adapter_test ${CMAKE_CURRENT_SOURCE_DIR}/config/hardware_rl31500.yaml)
  add_test(NAME d2_feedback_damping_test COMMAND d2_feedback_damping_test ${CMAKE_CURRENT_SOURCE_DIR}/config/hardware_rl31500.yaml)
  set_tests_properties(d2_rl31500_test PROPERTIES TIMEOUT 60)
  install(TARGETS d2_legacy_policy_regression DESTINATION lib/${PROJECT_NAME})
  install(FILES tests/fixtures/active_legacy.f32 DESTINATION share/${PROJECT_NAME}/tests/fixtures)
endif()
install(TARGETS rl_real_d2 rl_real_d2_stand imu_readonly_probe d2_literadio4_preview DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY ${WORKSPACE_SOURCE_ROOT}/policy/d2_active DESTINATION share/${PROJECT_NAME}/policy)
install(FILES README.md DESTINATION share/${PROJECT_NAME})
install(DIRECTORY docs DESTINATION share/${PROJECT_NAME})
install(FILES COPYING LICENSING.md THIRD_PARTY_NOTICES.md DESTINATION share/${PROJECT_NAME})
install(DIRECTORY LICENSES DESTINATION share/${PROJECT_NAME})
ament_package()
