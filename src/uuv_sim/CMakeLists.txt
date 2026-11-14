cmake_minimum_required(VERSION 3.8)
project(uuv_sim)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch scenarios meshes
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
