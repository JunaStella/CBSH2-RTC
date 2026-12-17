cmake_minimum_required (VERSION 4.0)

project(cbs)

#set(CMAKE_CXX_STANDARD 17)
#
#IF(NOT CMAKE_BUILD_TYPE)
#    SET(CMAKE_BUILD_TYPE "RELEASE")
#ENDIF()
#
#include_directories("inc")
#file(GLOB SOURCES "src/*.cpp")

set(CMAKE_CXX_STANDARD 23)
if (CMAKE_BUILD_TYPE STREQUAL "Release")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3")
else ()
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O0")
endif()

include_directories("inc")
file(GLOB SOURCES CONFIGURE_DEPENDS "src/*.cpp")

add_executable(cbs ${SOURCES})

# Find Boost
find_package(Boost CONFIG REQUIRED COMPONENTS program_options system filesystem)
include_directories( ${Boost_INCLUDE_DIRS} )
target_link_libraries(cbs ${Boost_LIBRARIES})

