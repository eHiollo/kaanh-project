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

add_library(timed_aj_plan SHARED timed_plan.cpp)
target_include_directories(timed_aj_plan PRIVATE ${kaanhbot_INCLUDE_DIRS})
target_link_libraries(timed_aj_plan PRIVATE
 /usr/kaanhbot/kaanhbot-2.5.10.6/lib/release/libkaanhbot_lib.so
 /usr/kaanh/kaanh-2.5.10.6/lib/release/libkaanh_lib.so
 /usr/aris/aris-2.5.10.6/lib/release/libaris_lib.so dl pthread)
target_link_options(timed_aj_plan PRIVATE -Wl,--disable-new-dtags)
set_target_properties(timed_aj_plan PROPERTIES BUILD_RPATH "/opt/etherlab/lib;/usr/kaanhbot/kaanhbot-2.5.10.6/lib/release;/usr/kaanh/kaanh-2.5.10.6/lib/release;/usr/aris/aris-2.5.10.6/lib/release")
enable_testing()
add_executable(timed_core_test timed_core_test.cpp)
add_test(NAME timed_core COMMAND timed_core_test)
add_executable(timed_tune timed_tune.cpp)
add_executable(offline_tracking offline_tracking.cpp)
