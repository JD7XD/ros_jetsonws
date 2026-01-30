if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)

  ament_add_gtest(test_rte_fragments test_rte_fragments.cpp)

  target_include_directories(
    test_rte_fragments
    PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../src>
           $<INSTALL_INTERFACE:include>)

  # Link with your main library (the one containing RteDeserializer)
  target_link_libraries(test_rte_fragments ${library_name})

  # Optional dependencies (if your library depends on any)
  ament_target_dependencies(test_rte_fragments ${dependencies})

  set_tests_properties(test_rte_fragments PROPERTIES TIMEOUT 300)

  # Lint checks
  set(ament_cmake_cppcheck_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_lint_cmake_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  set(ament_cmake_flake8_FOUND TRUE)
  set(ament_cmake_pep257_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()
