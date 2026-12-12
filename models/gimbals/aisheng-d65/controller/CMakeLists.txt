cmake_minimum_required(VERSION 3.22.1)
project(gz_aisheng_d65_controller LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_VISIBILITY_INLINES_HIDDEN ON)

find_package(gz-sim8 REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)
find_package(gz-plugin2 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc video tracking)

set(LOCAL_CORE ${CMAKE_CURRENT_SOURCE_DIR}/vendor/gimbal_core)
set(CONTROL_SOURCES
  src/control.cc
  src/kinematics.cc
  src/truth_tracking.cc
  src/inertial_los.cc
  ${LOCAL_CORE}/src/kinematics.cc
  ${LOCAL_CORE}/src/tracker.cc
  ${LOCAL_CORE}/src/mini_json.cc)

add_library(gz-aisheng-d65-controller SHARED src/gimbal_controller.cc ${CONTROL_SOURCES})
target_include_directories(gz-aisheng-d65-controller PRIVATE include ${LOCAL_CORE}/include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(gz-aisheng-d65-controller PRIVATE gz-sim8::core gz-transport13::core gz-msgs10::core gz-plugin2::core ${OpenCV_LIBRARIES})
set_target_properties(gz-aisheng-d65-controller PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

add_library(gz-aisheng-d65-target-motion SHARED src/target_motion.cc)
target_link_libraries(gz-aisheng-d65-target-motion PRIVATE gz-sim8::core gz-plugin2::core)
set_target_properties(gz-aisheng-d65-target-motion PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

include(GNUInstallDirs)
install(TARGETS gz-aisheng-d65-controller gz-aisheng-d65-target-motion
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})

include(CTest)
if(BUILD_TESTING)
  add_executable(aisheng-d65-control-test tests/control_test.cc ${CONTROL_SOURCES})
  target_include_directories(aisheng-d65-control-test PRIVATE include ${LOCAL_CORE}/include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(aisheng-d65-control-test PRIVATE ${OpenCV_LIBRARIES})
  add_test(NAME aisheng-d65-control COMMAND aisheng-d65-control-test)

  add_executable(aisheng-d65-telemetry-test tests/telemetry_test.cc ${LOCAL_CORE}/src/mini_json.cc)
  target_include_directories(aisheng-d65-telemetry-test PRIVATE include ${LOCAL_CORE}/include)
  add_test(NAME aisheng-d65-telemetry COMMAND aisheng-d65-telemetry-test)

  add_executable(aisheng-d65-control-schedule-test tests/control_schedule_test.cc)
  target_include_directories(aisheng-d65-control-schedule-test PRIVATE include)
  add_test(NAME aisheng-d65-control-schedule COMMAND aisheng-d65-control-schedule-test)

  add_executable(aisheng-d65-target-los-test tests/inertial_los_test.cc src/inertial_los.cc
    ${LOCAL_CORE}/src/kinematics.cc)
  target_include_directories(aisheng-d65-target-los-test PRIVATE include ${LOCAL_CORE}/include)
  add_test(NAME aisheng-d65-target-los COMMAND aisheng-d65-target-los-test)

  add_executable(aisheng-d65-lens-switch-test tests/lens_switch_test.cc ${CONTROL_SOURCES})
  target_include_directories(aisheng-d65-lens-switch-test PRIVATE include ${LOCAL_CORE}/include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(aisheng-d65-lens-switch-test PRIVATE ${OpenCV_LIBRARIES})
  add_test(NAME aisheng-d65-lens-switch COMMAND aisheng-d65-lens-switch-test)
endif()
