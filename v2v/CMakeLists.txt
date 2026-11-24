# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

enable_testing()

set(SOURCE_FILES
        src/Channel.cpp
        src/ChannelModel.cpp
        src/helpers.cpp
        src/SecureBSM.cpp
        src/Vehicle.cpp
        src/SimManager.cpp
        src/SumoInterface.cpp
        src/DeterministicTrafficBackend.cpp
        src/uniD.cpp
        src/VehicleStateSource.cpp
        include/VehicleStateSource.hpp
        include/TrafficBackend.hpp
        include/DeterministicTrafficBackend.hpp
        include/ChannelModel.hpp
)
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../cmake")

find_package(SUMO REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenSSL REQUIRED)

set(LIB_NAME v2v)

add_library(${LIB_NAME} ${SOURCE_FILES})

target_include_directories(v2v PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(${LIB_NAME} PUBLIC logger SUMO::libsumocpp OpenSSL::Crypto Eigen3::Eigen)
