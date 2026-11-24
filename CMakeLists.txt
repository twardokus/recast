# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

cmake_minimum_required(VERSION 3.10)
project(recast)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Catch2 3 REQUIRED)
find_package(OpenSSL REQUIRED)

add_subdirectory(logger)
add_subdirectory(v2v)

############

set(APP_NAME app)

add_executable(${APP_NAME} src/main.cpp ${SOURCE_FILES})
target_include_directories(${APP_NAME} PUBLIC "include")

target_link_libraries(app PRIVATE
        v2v
)

add_library(config src/config.cpp)
target_include_directories(config PUBLIC "${PROJECT_SOURCE_DIR}/include")

target_link_libraries(app PRIVATE config)

include(CTest)

if(BUILD_TESTING)
    find_package(Catch2 3 REQUIRED)
    add_subdirectory(tests)
endif()
