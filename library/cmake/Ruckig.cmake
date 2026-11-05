# Pinned, vendored Community build. Function scope keeps upstream generic
# option names from changing this project's tests or other dependencies.
set(D2_RUCKIG_SOURCE "${CMAKE_CURRENT_LIST_DIR}/../ruckig")
function(d2_add_ruckig)
  set(BUILD_SHARED_LIBS OFF)
  set(BUILD_CLOUD_CLIENT OFF)
  set(BUILD_EXAMPLES OFF)
  set(BUILD_TESTS OFF)
  set(BUILD_BENCHMARK OFF)
  set(BUILD_PYTHON_MODULE OFF)
  add_subdirectory("${D2_RUCKIG_SOURCE}"
                   "${CMAKE_CURRENT_BINARY_DIR}/ruckig" EXCLUDE_FROM_ALL)
  set_target_properties(ruckig PROPERTIES POSITION_INDEPENDENT_CODE ON)
endfunction()
d2_add_ruckig()
