cmake_minimum_required(VERSION 3.10)
project(dji_tello_lib_lite)
if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
  set(CMAKE_INSTALL_PREFIX "${CMAKE_SOURCE_DIR}/install" CACHE PATH "default install path" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenCV REQUIRED)

include_directories(${CMAKE_SOURCE_DIR}/include ${OpenCV_INCLUDE_DIRS})

add_library(tello_lib
    src/telloComunication.cpp
    src/telloInterface.cpp
)

target_link_libraries(tello_lib ${OpenCV_LIBS} pthread)

add_executable(tello_test src/fastTest.cpp)
target_link_libraries(tello_test tello_lib)

install(TARGETS tello_test DESTINATION bin)
install(TARGETS tello_lib DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
