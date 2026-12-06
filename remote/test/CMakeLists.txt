set(remote_tests
  remote_shm_ring_TEST.cc
  remote_sensor_ring_TEST.cc
  remote_sab_ring_TEST.cc
  remote_inproc_TEST.cc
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

if (NOT EMSCRIPTEN AND TARGET UNIT_remote_inproc_TEST)
  add_library(mock_embedded_backend SHARED mock_embedded_backend.cc)
  target_include_directories(mock_embedded_backend
    PRIVATE
      ${PROJECT_SOURCE_DIR}/include
      ${PROJECT_BINARY_DIR}/include
      ${PROJECT_SOURCE_DIR}/remote/include
      ${PROJECT_BINARY_DIR}/remote/include
  )
  target_link_libraries(mock_embedded_backend
    PRIVATE
      zenohc::lib
  )
  target_compile_definitions(UNIT_remote_inproc_TEST
    PRIVATE
      GZ_MOCK_EMBEDDED_BACKEND_LIB="$<TARGET_FILE:mock_embedded_backend>"
  )
  add_dependencies(UNIT_remote_inproc_TEST mock_embedded_backend)
endif()
