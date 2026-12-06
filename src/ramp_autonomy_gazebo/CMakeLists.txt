cmake_minimum_required(VERSION 3.8)
project(ramp_autonomy_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY models
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

ament_package()
