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
set_target_properties(joint_tracking_observer PROPERTIES BUILD_RPATH "/opt/etherlab/lib;/usr/kaanhbot/kaanhbot-2.5.10.6/lib/release;/usr/kaanh/kaanh-2.5.10.6/lib/release;/usr/aris/aris-2.5.10.6/lib/release;/usr/kaanhcode/kaanhcode-2.0.0/lib/release")

add_library(timed_aj_plan SHARED timed_plan.cpp)
target_include_directories(timed_aj_plan PRIVATE ${kaanhbot_INCLUDE_DIRS})
target_link_libraries(timed_aj_plan PRIVATE
 /usr/kaanhbot/kaanhbot-2.5.10.6/lib/release/libkaanhbot_lib.so
 /usr/kaanh/kaanh-2.5.10.6/lib/release/libkaanh_lib.so
 /usr/aris/aris-2.5.10.6/lib/release/libaris_lib.so dl pthread)
target_link_options(timed_aj_plan PRIVATE -Wl,--disable-new-dtags)
set_target_properties(timed_aj_plan PROPERTIES BUILD_RPATH "/opt/etherlab/lib;/usr/kaanhbot/kaanhbot-2.5.10.6/lib/release;/usr/kaanh/kaanh-2.5.10.6/lib/release;/usr/aris/aris-2.5.10.6/lib/release;/usr/kaanhcode/kaanhcode-2.0.0/lib/release")
enable_testing()
add_executable(timed_core_test timed_core_test.cpp)
add_test(NAME timed_core COMMAND timed_core_test)
add_executable(timed_tune timed_tune.cpp)
add_executable(offline_tracking offline_tracking.cpp)

# Registration tests use a no-op SDK init; never initialize a real or virtual bus.
add_library(timed_offline_init SHARED ../startup_login/tests/offline_init.cpp)
target_include_directories(timed_offline_init PRIVATE ${kaanhbot_INCLUDE_DIRS})
add_executable(timed_registration_test timed_registration_test.cpp)
target_include_directories(timed_registration_test PRIVATE ${kaanhbot_INCLUDE_DIRS})
target_link_libraries(timed_registration_test PRIVATE
 /usr/kaanhbot/kaanhbot-2.5.10.6/lib/release/libkaanhbot_lib.so
 /usr/kaanh/kaanh-2.5.10.6/lib/release/libkaanh_lib.so
 /usr/aris/aris-2.5.10.6/lib/release/libaris_lib.so
 /usr/kaanhcode/kaanhcode-2.0.0/lib/release/libkaanhcode_lib.so dl)
target_link_options(timed_registration_test PRIVATE -Wl,--disable-new-dtags)
set_target_properties(timed_registration_test PROPERTIES BUILD_RPATH "/opt/etherlab/lib;/usr/kaanhbot/kaanhbot-2.5.10.6/lib/release;/usr/kaanh/kaanh-2.5.10.6/lib/release;/usr/aris/aris-2.5.10.6/lib/release;/usr/kaanhcode/kaanhcode-2.0.0/lib/release")
foreach(scenario real virtual period tampered network missing)
 set(timed_test_bind "127.0.0.1")
 if(scenario STREQUAL "network")
  set(timed_test_bind "0.0.0.0")
 endif()
 add_test(NAME timed_registration_${scenario} COMMAND ${CMAKE_COMMAND} -E env
  "LD_PRELOAD=$<TARGET_FILE:timed_aj_plan>:${CMAKE_CURRENT_SOURCE_DIR}/../startup_login/libkaanh_startup_login.so:$<TARGET_FILE:timed_offline_init>"
  "KAANH_STARTUP_AUTO_LOGIN=0" "TIMED_AJ_UDP_PORT=0" "TIMED_AJ_BIND_ADDRESS=${timed_test_bind}" "TIMED_AJ_RECORD_DIR=${CMAKE_CURRENT_BINARY_DIR}"
  $<TARGET_FILE:timed_registration_test> ${CMAKE_CURRENT_SOURCE_DIR}/../kaanh.xml ${scenario})
 set_tests_properties(timed_registration_${scenario} PROPERTIES TIMEOUT 20)
endforeach()
add_executable(test_motion_test test_motion_test.cpp)
add_test(NAME timed_internal_motion COMMAND test_motion_test)
add_executable(fixed_a_test fixed_a_test.cpp)
add_test(NAME timed_fixed_A COMMAND fixed_a_test)
add_executable(hold_resume_test hold_resume_test.cpp)
add_test(NAME timed_hold_resume COMMAND hold_resume_test)
# Standalone recorded-input replay: no SDK, socket, or hardware access.
add_executable(tail_replay tail_replay.cpp)

add_executable(endpoint_capture_test endpoint_capture_test.cpp)
add_test(NAME timed_endpoint_capture COMMAND endpoint_capture_test)
add_executable(capture_engine_test capture_engine_test.cpp)
add_test(NAME timed_capture_engine COMMAND capture_engine_test)

# Loaded only by the isolated parallel virtual runner, never by kaanhbin.
add_library(virtual_rt_guard SHARED virtual_rt_guard.cpp)
target_include_directories(virtual_rt_guard PRIVATE ${kaanhbot_INCLUDE_DIRS} /opt/etherlab/include)
target_link_libraries(virtual_rt_guard PRIVATE /usr/aris/aris-2.5.10.6/lib/release/libaris_lib.so dl pthread)

add_executable(ee_kinematics_test ee_kinematics_test.cpp)
target_include_directories(ee_kinematics_test PRIVATE ${kaanhbot_INCLUDE_DIRS})
target_link_libraries(ee_kinematics_test PRIVATE /usr/aris/aris-2.5.10.6/lib/release/libaris_lib.so /usr/kaanh/kaanh-2.5.10.6/lib/release/libkaanh_lib.so /usr/kaanhbot/kaanhbot-2.5.10.6/lib/release/libkaanhbot_lib.so)
set_target_properties(ee_kinematics_test PROPERTIES BUILD_RPATH "/opt/etherlab/lib;/usr/kaanhbot/kaanhbot-2.5.10.6/lib/release;/usr/kaanh/kaanh-2.5.10.6/lib/release;/usr/aris/aris-2.5.10.6/lib/release")
add_test(NAME timed_ee_kinematics COMMAND ee_kinematics_test ${CMAKE_CURRENT_SOURCE_DIR}/../kaanh.xml)
add_executable(ee_fk ee_fk.cpp)
target_include_directories(ee_fk PRIVATE ${kaanhbot_INCLUDE_DIRS})
target_link_libraries(ee_fk PRIVATE /usr/aris/aris-2.5.10.6/lib/release/libaris_lib.so)
set_target_properties(ee_fk PROPERTIES BUILD_RPATH "/opt/etherlab/lib;/usr/aris/aris-2.5.10.6/lib/release")

# No SDK initialization, bus, sockets, or motion; inject a blocked recording job.
add_executable(recording_writer_test recording_writer_test.cpp)
target_link_libraries(recording_writer_test PRIVATE pthread)
add_test(NAME timed_recording_writer COMMAND recording_writer_test)
set_tests_properties(timed_recording_writer PROPERTIES TIMEOUT 10)
