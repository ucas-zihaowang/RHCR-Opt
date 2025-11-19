cmake_minimum_required(VERSION 2.8.3)
project(rhcropt)

set(CMAKE_BUILD_TYPE "Release")
ADD_COMPILE_OPTIONS(-std=c++11 )
ADD_COMPILE_OPTIONS(-std=c++14 )
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

find_package(Eigen3 REQUIRED)
find_package(PCL 1.7 REQUIRED)
find_package(nlohmann_json REQUIRED)


find_package(catkin REQUIRED COMPONENTS
    roscpp
    std_msgs
    geometry_msgs
    quadrotor_msgs
    plan_env
    libMultiRobotPlanning
    traj_opt
    traj_utils
    message_generation
    cv_bridge
)

# catkin_package(CATKIN_DEPENDS message_runtime)
catkin_package(
    INCLUDE_DIRS include
    LIBRARIES rhcropt
    CATKIN_DEPENDS plan_env libMultiRobotPlanning traj_opt traj_utils 
#  DEPENDS system_lib
)

include_directories(
    include
    SYSTEM
    ${catkin_INCLUDE_DIRS} ${PROJECT_SOURCE_DIR}/include
    ${EIGEN3_INCLUDE_DIR}
    ${PCL_INCLUDE_DIRS}
)


add_executable(ego_planner_node
    src/ego_planner_node.cpp 
    src/ego_replan_fsm.cpp
    src/planner_manager.cpp
)
target_link_libraries(ego_planner_node 
    ${catkin_LIBRARIES}
)
#add_dependencies(ego_planner_node ${${PROJECT_NAME}_EXPORTED_TARGETS})

# Core RHCROpt Algorithm
add_executable( ${PROJECT_NAME}_node
    src/rhcropt_node.cpp
    src/rhcropt_fsm.cpp
    src/rhcropt_manager.cpp
)
target_link_libraries( ${PROJECT_NAME}_node 
    ${catkin_LIBRARIES}
)

add_executable( traj_server src/traj_server.cpp )
target_link_libraries(traj_server ${catkin_LIBRARIES})
# add_dependencies(traj_server ${${PROJECT_NAME}_EXPORTED_TARGETS})

# Test libMultiRobotPlanningTest
add_executable( libMultiRobotPlanningTest
    test/libMultiRobotPlanningTest.cpp
)
target_link_libraries( libMultiRobotPlanningTest 
    ${catkin_LIBRARIES} 
)

# genRandomInstace
add_executable( genRandomInstance
    test/genRandomInstance.cpp
)
target_link_libraries( genRandomInstance 
    ${catkin_LIBRARIES} 
    nlohmann_json::nlohmann_json
)

# statistics data
add_executable( statisticsdata
    test/statisticsdata.cpp
)
target_link_libraries( statisticsdata 
    ${catkin_LIBRARIES}
)
