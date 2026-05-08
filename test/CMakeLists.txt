cmake_minimum_required(VERSION 3.8)
project(laser_test)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(SDK_PATH "../sdk")

if(WIN32)
  file(GLOB SDK_SRC
    "${SDK_PATH}/src/impl/windows/*.cpp"
    "${SDK_PATH}/src/*.cpp"
  )
else()
  file(GLOB SDK_SRC
    "${SDK_PATH}/src/impl/unix/*.cpp"
    "${SDK_PATH}/src/*.cpp"
  )
endif()

include_directories(
  ${SDK_PATH}/include
  ${SDK_PATH}/src
)

add_executable(laser_test
  main.cpp
  laser_test.cpp
  ${SDK_SRC}
)

if(NOT WIN32)
  target_link_libraries(laser_test rt pthread)
endif()
