cmake_minimum_required(VERSION 3.8)
project(autofuture_sim)

if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif ()

set(CMAKE_CXX_STANDARD 20)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(fsd_common_msgs REQUIRED)
find_package(gz-msgs10 REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz-sim8 REQUIRED)

# ── Gazebo 世界插件 ──
add_library(autofuture_sim_cone_map_system MODULE
    src/cone_map/cone_map_system.cpp
)
target_link_libraries(autofuture_sim_cone_map_system
    gz-sim8::gz-sim8
    gz-transport13::core
    gz-msgs10::gz-msgs10
)

# ── 感知节点 ──
add_executable(map_node
    src/map/map_node.cpp
)
target_link_libraries(map_node
    gz-transport13::core
    gz-msgs10::gz-msgs10
)
ament_target_dependencies(map_node
    rclcpp
    fsd_common_msgs
)

install(TARGETS autofuture_sim_cone_map_system map_node
    DESTINATION lib/${PROJECT_NAME}
)

# ── 车辆模型 ──
find_program(XACRO_EXECUTABLE xacro)
if(NOT XACRO_EXECUTABLE)
    message(FATAL_ERROR "xacro executable not found; please install the 'xacro' package")
endif()

set(CAR_MODEL_SRC_DIR ${CMAKE_CURRENT_SOURCE_DIR}/models/car)
set(CAR_MODEL_SDF ${CMAKE_CURRENT_BINARY_DIR}/models/car/car.sdf)

add_custom_command(
    OUTPUT ${CAR_MODEL_SDF}
    COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_CURRENT_BINARY_DIR}/models/car
    COMMAND ${XACRO_EXECUTABLE} car.sdf.xacro -o ${CAR_MODEL_SDF}
    WORKING_DIRECTORY ${CAR_MODEL_SRC_DIR}
    DEPENDS
        ${CAR_MODEL_SRC_DIR}/car.sdf.xacro
        ${CAR_MODEL_SRC_DIR}/wheels.xacro
        ${CAR_MODEL_SRC_DIR}/sensors.xacro
    COMMENT "Generating car.sdf from car.sdf.xacro"
    VERBATIM
)

add_custom_target(autofuture_sim_generate_car_sdf ALL
    DEPENDS ${CAR_MODEL_SDF}
)

install(DIRECTORY worlds models launch
    DESTINATION share/${PROJECT_NAME}
)

install(FILES ${CAR_MODEL_SDF}
    DESTINATION share/${PROJECT_NAME}/models/car
)

ament_package()