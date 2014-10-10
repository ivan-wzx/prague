cmake_minimum_required(VERSION 2.8)

project( SLIC_SEG )

find_package( OpenCV REQUIRED )

include_directories(include src)

file(GLOB SLICSEG_SRC_FILES "src/*.cpp")
file(GLOB SLICSEG_HEADERS "src/*.h")
add_executable( slicSegment ${SLICSEG_SRC_FILES} ${SLICSEG_HEADERS})
target_link_libraries( slicSegment ${OpenCV_LIBS} )