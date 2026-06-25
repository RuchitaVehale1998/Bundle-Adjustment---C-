find_package(GTest REQUIRED)
include(GoogleTest)

add_executable(ba_tests
  test_camera.cpp
  test_jacobian.cpp
  test_solver.cpp
)
target_link_libraries(ba_tests PRIVATE ba GTest::gtest_main)

# Register each TEST(...) with ctest so `ctest` runs them individually.
gtest_discover_tests(ba_tests)
