cmake_minimum_required(VERSION 3.13)

project(WarthogAnyangle
	VERSION 0.0.1
	LANGUAGES CXX C)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED TRUE)

# warthog modules
include(cmake/warthog.cmake)

warthog_module_declare(warthog-core v0.5.0)
warthog_module_declare(warthog-jps v0.5.1)
warthog_module(warthog-core)
warthog_module(warthog-jps)

# add_executable(app main.cpp)
# target_link_libraries(app PUBLIC warthog::core)
