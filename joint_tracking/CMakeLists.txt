cmake_minimum_required(VERSION 3.16)
project(joint_tracking_observer LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(kaanhbot REQUIRED PATHS /usr/kaanhbot)
add_library(joint_tracking_observer SHARED observer.cpp)
target_include_directories(joint_tracking_observer PRIVATE ${kaanhbot_INCLUDE_DIRS})
target_link_libraries(joint_tracking_observer PRIVATE
 /usr/kaanhbot/kaanhbot-2.5.10.6/lib/release/libkaanhbot_lib.so
 /usr/kaanh/kaanh-2.5.10.6/lib/release/libkaanh_lib.so
 /usr/aris/aris-2.5.10.6/lib/release/libaris_lib.so dl)
target_link_options(joint_tracking_observer PRIVATE -Wl,--disable-new-dtags)
set_target_properties(joint_tracking_observer PROPERTIES BUILD_RPATH "/opt/etherlab/lib;/usr/kaanhbot/kaanhbot-2.5.10.6/lib/release;/usr/kaanh/kaanh-2.5.10.6/lib/release;/usr/aris/aris-2.5.10.6/lib/release")
