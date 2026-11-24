cmake_minimum_required(VERSION 3.8)
project(fleet_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_fault_injection.py TIMEOUT 90)
  add_launch_test(test/test_anomaly_detection.py TIMEOUT 90)
endif()

ament_package()
