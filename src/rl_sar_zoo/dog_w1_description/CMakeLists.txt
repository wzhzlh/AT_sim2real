cmake_minimum_required(VERSION 3.5)
project(dog_w1_description VERSION 1.0.0)

find_package(ament_cmake REQUIRED)
find_package(urdf REQUIRED)
find_package(xacro REQUIRED)
find_package(robot_state_publisher REQUIRED)

foreach(dir meshes urdf mjcf launch rviz config)
    if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/${dir})
        install(
            DIRECTORY ${dir}/
            DESTINATION share/${PROJECT_NAME}/${dir}
        )
    endif()
endforeach()

ament_package()
