cmake_minimum_required(VERSION 3.8)
project(omron_moma_simulation_extended)

find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_simulation test/test_simulation.py)
endif()

ament_package()