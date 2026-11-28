cmake_minimum_required(VERSION 3.8)
project(aircraft_inspector_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf meshes launch rviz config worlds
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(
    test_kinematics
    test/test_kinematics.py
    TIMEOUT 60
  )
endif()

ament_package()
