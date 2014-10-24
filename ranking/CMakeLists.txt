cmake_minimum_required(VERSION 2.8)

project( RANKING )

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++11")

find_package(OpenMP REQUIRED)
if (OPENMP_FOUND)
	set (CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
	set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
endif()

find_package( OpenCV REQUIRED )
find_package(PCL 1.7 REQUIRED COMPONENTS common search surface filters)

link_directories(${PCL_LIBRARY_DIRS})

add_definitions(${PCL_DEFINITIONS})

set(CMAKE_CXX_FLAGS_RELEASE "-O3")
set(CMAKE_BUILD_TYPE Release)

include_directories(include src ${PCL_INCLUDE_DIRS} ${OPENCV_INCLUDE_DIR})

file(GLOB RANKING_SRC_FILES "src/*.cpp")
file(GLOB RANKING_HEADERS "src/*.h")
add_executable( propRanking ${RANKING_SRC_FILES} ${RANKING_HEADERS})
target_link_libraries( propRanking ${OpenCV_LIBS} ${PCL_LIBRARIES})
