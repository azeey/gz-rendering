# Collect source files into the "sources" variable and unit test files into the
# "gtest_sources" variable.
gz_get_libsources_and_unittests(sources gtest_sources)

if (MSVC)
  set_source_files_properties(${sources} ${gtest_sources} COMPILE_FLAGS "/wd4251")
endif()

set(engine_name "remote")

gz_add_component(${engine_name} SOURCES ${sources} GET_TARGET_NAME remote_target)

target_include_directories(${remote_target}
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_compile_definitions(${remote_target}
  PRIVATE
    GZ_RENDERING_REMOTE_IN_LIB=1
)

target_link_libraries(${remote_target}
  PUBLIC
    ${gz-common_LIBRARIES}
    gz-math::eigen3
  PRIVATE
    gz-plugin::register
)

if (NOT EMSCRIPTEN)
  target_link_libraries(${remote_target} PRIVATE zenohc::lib)

  if (UNIX AND NOT APPLE)
    target_link_libraries(${remote_target} PRIVATE rt ${CMAKE_DL_LIBS})
  endif()

  # Ensure libzenohc directory is in INSTALL_RPATH so dlopen resolves it cleanly
  get_target_property(_zenoh_loc zenohc::lib IMPORTED_LOCATION)
  if (NOT _zenoh_loc AND TARGET __zenohc_shared)
    get_target_property(_zenoh_loc __zenohc_shared IMPORTED_LOCATION)
  endif()
  if (_zenoh_loc)
    get_filename_component(_zenoh_lib_dir "${_zenoh_loc}" DIRECTORY)
    set(remote_target_install_rpath ${CMAKE_INSTALL_RPATH})
    list(APPEND remote_target_install_rpath "${_zenoh_lib_dir}")
    set_property(
      TARGET ${remote_target}
      PROPERTY INSTALL_RPATH
      ${remote_target_install_rpath}
    )
  endif()
endif()

# Install plugin into engine-plugins directory (same convention as ogre2)
install(TARGETS ${remote_target}
  DESTINATION ${GZ_RENDERING_ENGINE_RELATIVE_INSTALL_DIR})

