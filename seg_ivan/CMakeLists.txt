cmake_minimum_required(VERSION 2.8)

project( SLIC_SEG )

find_package( OpenCV REQUIRED )
find_package(PCL 1.6 REQUIRED COMPONENTS common io search visualization surface)

link_directories(${PCL_LIBRARY_DIRS})

add_definitions(${PCL_DEFINITIONS})

include_directories(include src ${PCL_INCLUDE_DIRS})

file(GLOB SLICSEG_SRC_FILES "src/*.cpp")
file(GLOB SLICSEG_HEADERS "src/*.h")
add_executable( slicSegment ${SLICSEG_SRC_FILES} ${SLICSEG_HEADERS})
target_link_libraries( slicSegment ${OpenCV_LIBS} ${PCL_LIBRARIES})