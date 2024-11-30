cmake_minimum_required(VERSION 3.0.2)
project(ltv_mpc)

add_compile_options(-std=c++17)
set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O3 -std=c++17 -O3 -lm -lblas -llapack -mavx2 -march=native")
# set(CMAKE_CXX_FLAGS "-std=c++17 -O3 -lm -lblas -llapack")

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  dynamic_reconfigure 
  visualization_msgs
  as_msgs
)

find_package(OpenMP)
find_package(Eigen3 REQUIRED)

generate_dynamic_reconfigure_options(
  cfg/dynamic.cfg
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
)

# target_include_directories(${PROJECT_NAME} PRIVATE "/usr/include/eigen3")
# target_include_directories(${PROJECT_NAME}_exec PRIVATE "/usr/include/eigen3")

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
)

add_executable(${PROJECT_NAME}_exec src/main.cpp)

add_library(${PROJECT_NAME}
  src/mpc.cpp 
  src/utils/params.cpp
  src/utils/vis_tools.cpp
)

target_link_libraries(${PROJECT_NAME}_exec 
  ${catkin_LIBRARIES} 
  ${PROJECT_NAME} 
  OpenMP::OpenMP_CXX
)

target_link_libraries(${PROJECT_NAME} 
  ${catkin_LIBRARIES} 
  OpenMP::OpenMP_CXX
)

add_dependencies(${PROJECT_NAME} ${PROJECT_NAME}_gencfg)
