cmake_minimum_required(VERSION 3.16)
project(g_test LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)


add_executable(g_test collision_detection/geometry/surrogate/sp_surrogate.cpp "lbf/main.cpp" "collision_detection/io/dxf_util.h")
target_include_directories(g_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/collision_detection)
target_include_directories(g_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/lbf)
target_include_directories(g_test PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include/CLI11" 
"${CMAKE_CURRENT_SOURCE_DIR}/include/spdlog-1.x/include" 
"${CMAKE_CURRENT_SOURCE_DIR}/include/json" 
"${CMAKE_CURRENT_SOURCE_DIR}/include/libdxfrw-master/src" 
"${CMAKE_CURRENT_SOURCE_DIR}/include/Clipper2-main/CPP/include")
target_link_directories(g_test PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include/libdxfrw-master/build/Debug" 
"${CMAKE_CURRENT_SOURCE_DIR}/include/Clipper2-main/CPP/build/Debug")
#target_include_directories(g_test PRIVATE "D:\\packages\\spdlog-1.x\\include")
#target_include_directories(g_test PRIVATE "D:\\packages\\json")
#target_include_directories(g_test PRIVATE "D:\\packages\\libdxfrw-master\\src")
#target_link_directories(g_test PRIVATE "D:\\packages\\libdxfrw-master\\build\\Debug")
#target_include_directories(g_test PRIVATE "D:\\packages\\Clipper2-main\\CPP\\include")
#target_link_directories(g_test PRIVATE "D:\\packages\\Clipper2-main\\CPP\\build\\Debug")
target_link_libraries(g_test Clipper2 dxfrw)
target_compile_options(g_test PRIVATE /utf-8)

if(MSVC)
    target_compile_options(g_test PRIVATE /bigobj)
endif()