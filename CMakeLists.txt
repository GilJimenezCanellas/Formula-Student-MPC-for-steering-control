cmake_minimum_required(VERSION 3.0.2)
project(ltv_mpc)

add_compile_options(-std=c++17)
set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O3 -std=c++17 -O3 -lm -lblas -llapack -mavx2 -march=native")
# set(CMAKE_CXX_FLAGS "-std=c++17 -O3 -lm -lblas -llapack")

find_package(catkin REQUIRED COMPONENTS
  roscpp
  roslib
  rospy
  std_msgs
  dynamic_reconfigure 
  visualization_msgs
  as_msgs
)

find_package(OpenMP)
find_package(Eigen3 REQUIRED)

# Add the paths where BLASFEO and HPIPM are cloned
set(BLASFEO_DIR ~/blasfeo)
set(HPIPM_DIR ~/hpipm)

# Find HPIPM and BLASFEO libraries
find_library(BLASFEO_LIBRARIES NAMES blasfeo PATHS ${BLASFEO_DIR}/lib)
find_library(HPIPM_LIBRARIES NAMES hpipm PATHS ${HPIPM_DIR}/lib)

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
  ${BLASFEO_DIR}/include  # Add BLASFEO include path
  ${HPIPM_DIR}/include   # Add HPIPM include path
)

add_executable(${PROJECT_NAME}_exec src/main.cpp)

add_library(${PROJECT_NAME}
  src/mpc.cpp 
  src/utils/params.cpp
  src/utils/vis_tools.cpp
  src/utils/solver.cpp
)

target_link_libraries(${PROJECT_NAME}_exec 
  ${catkin_LIBRARIES} 
  ${PROJECT_NAME} 
  OpenMP::OpenMP_CXX
  ${HPIPM_LIBRARIES}  # Linking HPIPM
  ${BLASFEO_LIBRARIES}  # Linking BLASFEO
)

target_link_libraries(${PROJECT_NAME} 
  ${catkin_LIBRARIES} 
  OpenMP::OpenMP_CXX
  ${HPIPM_LIBRARIES}  # Linking HPIPM
  ${BLASFEO_LIBRARIES}  # Linking BLASFEO
)

add_dependencies(${PROJECT_NAME} ${PROJECT_NAME}_gencfg)
