set(remote_tests
  remote_shm_ring_TEST.cc
  remote_sensor_ring_TEST.cc
  remote_sab_ring_TEST.cc
  remote_protocol_TEST.cc
  remote_scene_TEST.cc
  remote_engine_plugin_TEST.cc
)

set(remote_test_deps ${PROJECT_LIBRARY_TARGET_NAME}-remote)
if (NOT EMSCRIPTEN)
  list(APPEND remote_test_deps zenohc::lib)
  if (UNIX AND NOT APPLE)
    list(APPEND remote_test_deps rt)
  endif()
endif()

gz_build_tests(
  TYPE UNIT
  SOURCES ${remote_tests}
  LIB_DEPS ${remote_test_deps}
  ENVIRONMENT
    GZ_RENDERING_INSTALL_PREFIX=${CMAKE_INSTALL_PREFIX}
    GZ_RENDERING_PLUGIN_PATH=${CMAKE_BINARY_DIR}/lib
)
