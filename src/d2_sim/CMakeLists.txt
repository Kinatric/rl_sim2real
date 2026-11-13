cmake_minimum_required(VERSION 3.20)
project(d2_mujoco_sim LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
get_filename_component(PROJECT_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
include("${PROJECT_ROOT}/library/cmake/Ruckig.cmake")
find_package(Threads REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(OpenGL REQUIRED)
find_package(glfw3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
include(CTest)
foreach(dep MUJOCO_ROOT ONNXRUNTIME_ROOT)
  if(NOT DEFINED ${dep})
    message(FATAL_ERROR "Run ./build.sh -mj to prepare ${dep}")
  endif()
endforeach()
file(STRINGS "${MUJOCO_ROOT}/include/mujoco/mujoco.h" MJ_VERSION REGEX "^#define mjVERSION_HEADER +337$")
if(NOT MJ_VERSION)
  message(FATAL_ERROR "MuJoCo 3.3.7 required")
endif()
add_library(mujoco SHARED IMPORTED)
set_target_properties(mujoco PROPERTIES IMPORTED_LOCATION "${MUJOCO_ROOT}/lib/libmujoco.so.3.3.7"
  INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_ROOT}/include")
add_library(onnxruntime SHARED IMPORTED)
set_target_properties(onnxruntime PROPERTIES IMPORTED_LOCATION "${ONNXRUNTIME_ROOT}/lib/libonnxruntime.so.1.22.0"
  INTERFACE_INCLUDE_DIRECTORIES "${ONNXRUNTIME_ROOT}/include")
add_library(sim_ui STATIC
  third_party/lodepng/lodepng.cpp
  "${MUJOCO_ROOT}/simulate/simulate.cc"
  "${MUJOCO_ROOT}/simulate/glfw_adapter.cc"
  "${MUJOCO_ROOT}/simulate/glfw_dispatch.cc"
  "${MUJOCO_ROOT}/simulate/platform_ui_adapter.cc")
target_include_directories(sim_ui SYSTEM PUBLIC "${MUJOCO_ROOT}/simulate")
target_include_directories(sim_ui PRIVATE third_party/lodepng)
target_link_libraries(sim_ui PUBLIC mujoco glfw OpenGL::GL Threads::Threads ${CMAKE_DL_LIBS})
add_library(d2_sim_shared INTERFACE)
target_include_directories(d2_sim_shared INTERFACE include
  "${PROJECT_ROOT}/src/d2_deploy/include"
  "${PROJECT_ROOT}/src/robot_core/include"
  "${PROJECT_ROOT}/src/robot_core/include/robot_core/fsm"
  "${PROJECT_ROOT}/src/robot_core/include/robot_core/logger"
  "${PROJECT_ROOT}/src/robstride_can/include")
target_compile_definitions(d2_sim_shared INTERFACE PROJECT_ROOT="${PROJECT_ROOT}")
target_link_libraries(d2_sim_shared INTERFACE ruckig::ruckig sim_ui onnxruntime yaml-cpp OpenSSL::Crypto)
set(CMAKE_BUILD_RPATH "${MUJOCO_ROOT}/lib;${ONNXRUNTIME_ROOT}/lib")
set(CMAKE_INSTALL_RPATH "${MUJOCO_ROOT}/lib;${ONNXRUNTIME_ROOT}/lib")
add_executable(rl_sim_mujoco_d2 src/rl_sim_mujoco_d2.cpp)
target_link_libraries(rl_sim_mujoco_d2 PRIVATE d2_sim_shared)
target_compile_options(rl_sim_mujoco_d2 PRIVATE -Wall -Wextra)
install(TARGETS rl_sim_mujoco_d2 RUNTIME DESTINATION bin)
add_library(d2_mapping_io STATIC
  "${PROJECT_ROOT}/src/robstride_can/src/protocol.cpp"
  "${PROJECT_ROOT}/src/atom_imu/src/protocol.cpp"
  "${PROJECT_ROOT}/src/atom_imu/src/reader.cpp"
  "${PROJECT_ROOT}/src/atom_imu/src/serial.cpp")
target_include_directories(d2_mapping_io PUBLIC include
  "${PROJECT_ROOT}/src/robstride_can/include"
  "${PROJECT_ROOT}/src/atom_imu/include")
target_link_libraries(d2_mapping_io PUBLIC sim_ui yaml-cpp)
add_executable(rl_real2mujoco_d2 src/rl_real2mujoco_d2.cpp)
target_link_libraries(rl_real2mujoco_d2 PRIVATE d2_mapping_io)
target_compile_definitions(rl_real2mujoco_d2 PRIVATE PROJECT_ROOT="${PROJECT_ROOT}")
target_compile_options(rl_real2mujoco_d2 PRIVATE -Wall -Wextra)
install(TARGETS rl_real2mujoco_d2 RUNTIME DESTINATION bin)
if(BUILD_TESTING)
  add_executable(adaptive_lie_regression tests/adaptive_lie_regression.cpp)
  target_link_libraries(adaptive_lie_regression PRIVATE d2_sim_shared)
  add_test(NAME adaptive_lie_dynamics COMMAND adaptive_lie_regression "${PROJECT_ROOT}/log/mujoco/adaptive-lie")
  set_tests_properties(adaptive_lie_dynamics PROPERTIES TIMEOUT 300 LABELS "dynamics;lie")
  add_executable(d2_adaptive_lie_test "${PROJECT_ROOT}/src/d2_deploy/tests/adaptive_lie_test.cpp")
  target_link_libraries(d2_adaptive_lie_test PRIVATE d2_sim_shared)
  add_test(NAME d2_adaptive_lie COMMAND d2_adaptive_lie_test
    "${PROJECT_ROOT}/src/d2_deploy/config/hardware_rl31500.yaml" "${PROJECT_ROOT}/src/d2_deploy/config/d2_mujoco.yaml")
  add_library(joystick_fixture SHARED "${PROJECT_ROOT}/src/d2_deploy/tests/gamepad_fixture.cpp")
  target_link_libraries(joystick_fixture PRIVATE Threads::Threads ${CMAKE_DL_LIBS})
  add_executable(joystick_reader_test "${PROJECT_ROOT}/src/d2_deploy/tests/joystick_reader_test.cpp")
  target_include_directories(joystick_reader_test PRIVATE "${PROJECT_ROOT}/src/d2_deploy/include")
  target_link_libraries(joystick_reader_test PRIVATE Threads::Threads ruckig::ruckig)
  add_test(NAME joystick_reader COMMAND ${CMAKE_COMMAND} -E env
    "LD_PRELOAD=$<TARGET_FILE:joystick_fixture>" $<TARGET_FILE:joystick_reader_test> --simulate)
  set_tests_properties(joystick_reader PROPERTIES TIMEOUT 15)
  add_executable(velocity_regression tests/velocity_regression.cpp)
  target_link_libraries(velocity_regression PRIVATE d2_sim_shared)
  add_test(NAME velocity_dynamics COMMAND velocity_regression "${PROJECT_ROOT}/log/mujoco/velocity-regression.json")
  set_tests_properties(velocity_dynamics PROPERTIES TIMEOUT 900 LABELS "dynamics;full_range")
  add_executable(velocity_preplan_regression tests/velocity_preplan_regression.cpp)
  target_link_libraries(velocity_preplan_regression PRIVATE d2_sim_shared)
  add_test(NAME velocity_preplan COMMAND velocity_preplan_regression "${PROJECT_ROOT}/log/mujoco/velocity-preplan.json")
  set_tests_properties(velocity_preplan PROPERTIES TIMEOUT 60 LABELS "dynamics;historical_failures")
  foreach(name velocity_control ruckig_velocity gamepad navigation)
    add_executable(d2_${name}_test "${PROJECT_ROOT}/src/d2_deploy/tests/${name}_test.cpp")
    target_include_directories(d2_${name}_test PRIVATE "${PROJECT_ROOT}/src/d2_deploy/include")
    target_link_libraries(d2_${name}_test PRIVATE Threads::Threads ruckig::ruckig)
    add_test(NAME d2_${name} COMMAND d2_${name}_test)
  endforeach()
  add_executable(d2_rl31500_test "${PROJECT_ROOT}/src/d2_deploy/tests/rl31500_test.cpp")
  target_link_libraries(d2_rl31500_test PRIVATE d2_sim_shared)
  add_test(NAME d2_shared_controller COMMAND d2_rl31500_test "${PROJECT_ROOT}/policy/d2_active"
    "${PROJECT_ROOT}/src/d2_deploy/config/hardware_rl31500.yaml"
    "${PROJECT_ROOT}/src/d2_deploy/config/d2_mujoco.yaml"
    "${PROJECT_ROOT}/src/d2_deploy/config/d2_mapping.yaml")
  add_executable(d2_mapping_test tests/d2_mapping_test.cpp)
  target_link_libraries(d2_mapping_test PRIVATE d2_mapping_io)
  add_test(NAME d2_mapping COMMAND d2_mapping_test
    "${PROJECT_ROOT}/src/d2_deploy/config/d2_mapping.yaml"
    "${CMAKE_CURRENT_SOURCE_DIR}/models/scene_flat.xml")
  add_test(NAME d2_mapping_model COMMAND rl_real2mujoco_d2 --check-model)
  add_test(NAME d2_mapping_preview COMMAND rl_real2mujoco_d2 --preview --headless --duration 0.1)
  set_tests_properties(d2_mapping_preview PROPERTIES TIMEOUT 10)
  add_executable(sim_contract_test tests/sim_contract_test.cpp)
  target_link_libraries(sim_contract_test PRIVATE d2_sim_shared)
  add_test(NAME sim_contract COMMAND sim_contract_test)
  add_test(NAME model_check COMMAND rl_sim_mujoco_d2 --check-model)
  add_test(NAME sim_physics COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/tests/acceptance.py"
    --binary $<TARGET_FILE:rl_sim_mujoco_d2> --output "${PROJECT_ROOT}/log/mujoco/acceptance")
  set_tests_properties(sim_physics PROPERTIES TIMEOUT 180)
  add_test(NAME dependency_download COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_download.py")
  add_executable(sim_terrain_test tests/terrain_test.cpp)
  target_link_libraries(sim_terrain_test PRIVATE d2_sim_shared)
  add_test(NAME sim_terrain COMMAND sim_terrain_test)
  add_test(NAME zero_command_drift COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/tests/zero_drift.py"
    --binary $<TARGET_FILE:rl_sim_mujoco_d2> --output "${PROJECT_ROOT}/log/mujoco/zero-drift")
  set_tests_properties(zero_command_drift PROPERTIES TIMEOUT 180)
  add_test(NAME locomotion_smoke COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/tests/locomotion_smoke.py"
    --binary $<TARGET_FILE:rl_sim_mujoco_d2> --output "${PROJECT_ROOT}/log/mujoco/locomotion-smoke")
  set_tests_properties(locomotion_smoke PROPERTIES TIMEOUT 120)
endif()
install(DIRECTORY "${PROJECT_ROOT}/policy/d2_active" DESTINATION share/d2_mujoco_sim/policy)
install(DIRECTORY config DESTINATION share/d2_mujoco_sim)

# Ship software, hardware and upstream notices with the standalone simulator.
install(FILES COPYING LICENSING.md THIRD_PARTY_NOTICES.md DESTINATION share/${PROJECT_NAME})
install(DIRECTORY LICENSES DESTINATION share/${PROJECT_NAME})
