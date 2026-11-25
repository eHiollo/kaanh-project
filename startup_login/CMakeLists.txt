cmake_minimum_required(VERSION 3.16)
project(kaanh_startup_login LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(KAANH_SDK_VERSION "2.5.10.6" CACHE STRING "Controller SDK version; must match kaanhbin")
add_link_options(-Wl,--disable-new-dtags)
set(CMAKE_BUILD_RPATH /opt/etherlab/lib /usr/kaanhbot/kaanhbot-${KAANH_SDK_VERSION}/lib/release /usr/kaanh/kaanh-${KAANH_SDK_VERSION}/lib/release /usr/kaanhcode/kaanhcode-2.0.0/lib/release /usr/aris/aris-${KAANH_SDK_VERSION}/lib/release)
find_package(kaanhbot REQUIRED PATHS /usr/kaanhbot)
# The installed SDK config references an unavailable Boost development target.
# Link the installed shared libraries; their runtime dependencies remain intact.
set(LOGIN_SDK_LIBRARIES
    /usr/kaanhbot/kaanhbot-${KAANH_SDK_VERSION}/lib/release/libkaanhbot_lib.so
    /usr/kaanh/kaanh-${KAANH_SDK_VERSION}/lib/release/libkaanh_lib.so
    /usr/aris/aris-${KAANH_SDK_VERSION}/lib/release/libaris_lib.so
    /usr/kaanhcode/kaanhcode-2.0.0/lib/release/libkaanhcode_lib.so)
find_package(Threads REQUIRED)
add_library(runtime_recorder_core STATIC ../runtime_recorder/recorder.cpp)
set_target_properties(runtime_recorder_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(runtime_recorder_core PUBLIC ../runtime_recorder ${kaanhbot_INCLUDE_DIRS})
target_link_libraries(runtime_recorder_core PUBLIC Threads::Threads)
add_library(kaanh_startup_login SHARED startup_login_hook.cpp ../runtime_recorder/sdk_adapter.cpp)
target_include_directories(kaanh_startup_login PRIVATE ${kaanhbot_INCLUDE_DIRS})
target_compile_definitions(kaanh_startup_login PRIVATE KAANH_RECORDER_SDK_VERSION="${KAANH_SDK_VERSION}")
target_link_libraries(kaanh_startup_login PRIVATE runtime_recorder_core ${LOGIN_SDK_LIBRARIES} dl)
include(CTest)
if(BUILD_TESTING)
    add_executable(runtime_recorder_test ../runtime_recorder/tests/core_test.cpp)
    target_link_libraries(runtime_recorder_test PRIVATE runtime_recorder_core)
    foreach(scenario normal timeout overflow rotation capacity write_error recovery shutdown rotation_crash)
        add_test(NAME runtime_recorder_${scenario} COMMAND runtime_recorder_test ${scenario})
        set_tests_properties(runtime_recorder_${scenario} PROPERTIES TIMEOUT 20)
    endforeach()
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    add_test(NAME startup_login_launcher COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/launcher_test.py
        ${CMAKE_CURRENT_SOURCE_DIR}/../kaanhbin $<TARGET_FILE:kaanh_startup_login>)
    add_test(NAME runtime_recorder_tool COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../runtime_recorder/tests/tool_test.py $<TARGET_FILE:runtime_recorder_test>)
    add_executable(runtime_recorder_adapter_test ../runtime_recorder/tests/adapter_test.cpp)
    target_link_libraries(runtime_recorder_adapter_test PRIVATE kaanh_startup_login runtime_recorder_core ${LOGIN_SDK_LIBRARIES})
    add_test(NAME runtime_recorder_sdk_adapter COMMAND runtime_recorder_adapter_test)
    set_tests_properties(runtime_recorder_sdk_adapter PROPERTIES TIMEOUT 30 SKIP_RETURN_CODE 77)
    add_executable(runtime_recorder_offline_adapter_test ../runtime_recorder/tests/offline_adapter_test.cpp)
    target_link_libraries(runtime_recorder_offline_adapter_test PRIVATE kaanh_startup_login runtime_recorder_core ${LOGIN_SDK_LIBRARIES})
    add_test(NAME runtime_recorder_offline_sdk_adapter COMMAND runtime_recorder_offline_adapter_test)
    set_tests_properties(runtime_recorder_offline_sdk_adapter PROPERTIES TIMEOUT 20)
    add_executable(startup_login_test tests/startup_login_test.cpp)
    target_include_directories(startup_login_test PRIVATE . ${kaanhbot_INCLUDE_DIRS})
    target_link_libraries(startup_login_test PRIVATE ${LOGIN_SDK_LIBRARIES})
    foreach(scenario normal other audit missing)
        add_test(NAME startup_login_${scenario} COMMAND startup_login_test ${scenario})
    endforeach()
endif()
if(BUILD_TESTING)
    add_library(offline_init SHARED tests/offline_init.cpp)
    target_include_directories(offline_init PRIVATE ${kaanhbot_INCLUDE_DIRS})
    add_test(NAME startup_login_hook COMMAND ${CMAKE_COMMAND} -E env
        "LD_PRELOAD=$<TARGET_FILE:kaanh_startup_login>:$<TARGET_FILE:offline_init>"
        "KAANH_STARTUP_AUTO_LOGIN=1"
        $<TARGET_FILE:startup_login_test> hook)
    add_test(NAME startup_login_hook_no_auto_login COMMAND ${CMAKE_COMMAND} -E env
        "LD_PRELOAD=$<TARGET_FILE:kaanh_startup_login>:$<TARGET_FILE:offline_init>"
        "KAANH_STARTUP_AUTO_LOGIN=0"
        $<TARGET_FILE:startup_login_test> hook_off)
endif()
