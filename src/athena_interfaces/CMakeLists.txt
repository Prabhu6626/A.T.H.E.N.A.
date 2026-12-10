cmake_minimum_required(VERSION 3.16)
project(athena_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME} "srv/Command.srv" "action/Mission.action")
ament_export_dependencies(rosidl_default_runtime)

ament_package()
