# Host build of the co-processor core: its unit tests and the pty simulator.
# The board build is the Arduino sketch in arduino/coproc; see README.md.
cmake_minimum_required(VERSION 3.16)
project(microduck_coproc CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# The board builds without exceptions or RTTI; so does the host, so nothing creeps in that only
# compiles here.
set(COPROC_FLAGS -Wall -Wextra -Werror -fno-exceptions -fno-rtti)

set(COPROC_CORE_SOURCES core/coproc.cpp core/feetech_protocol.cpp core/feetech_bus.cpp
  core/bmi270.cpp core/bmi270_config.cpp core/imu_fusion.cpp core/twim_port.cpp)

# The IMU's arithmetic is float on the board's single-precision FPU: a double that creeps in is a
# software routine there, so these files refuse one.
set_source_files_properties(core/bmi270.cpp core/imu_fusion.cpp core/twim_port.cpp PROPERTIES
  COMPILE_OPTIONS "-Wdouble-promotion;-Wfloat-conversion")

add_library(coproc_core STATIC ${COPROC_CORE_SOURCES})
target_include_directories(coproc_core PUBLIC core third_party/ArduinoJson)
target_compile_options(coproc_core PRIVATE ${COPROC_FLAGS})

set(COPROC_TEST_SOURCES
  test/main.cpp
  test/test_protocol.cpp
  test/test_session.cpp
  test/test_watchdog.cpp
  test/test_framing.cpp
  test/test_cmd_scan.cpp
  test/test_byte_ring.cpp
  test/test_state_json.cpp
  test/test_state_text.cpp
  test/test_memory.cpp
  test/test_status_led.cpp
  test/test_feetech_protocol.cpp
  test/test_feetech_bus.cpp
  test/test_imu_fusion.cpp
  test/test_bmi270.cpp
  test/test_drdy_pacing.cpp
  test/test_twim.cpp
  test/test_cpu_meter.cpp
  test/test_frame_stages.cpp)

# The tests themselves use std::function and friends, so they keep exceptions; the core does not.
# They use a thread too: the receive ring is checked with a writer and a reader running at once.
find_package(Threads REQUIRED)
add_executable(coproc_tests ${COPROC_TEST_SOURCES})
target_link_libraries(coproc_tests PRIVATE coproc_core Threads::Threads)
target_compile_options(coproc_tests PRIVATE -Wall -Wextra -Werror)

# The same core with half the board's arena, to exhaust on purpose — and the whole suite runs on it:
# the core must neither crash nor write a cut line whatever the arena, and the hello answer, its
# longest line, degrades rather than going unanswered (coproc.md §6.1).
add_library(coproc_core_small STATIC ${COPROC_CORE_SOURCES})
target_include_directories(coproc_core_small PUBLIC core third_party/ArduinoJson)
target_compile_definitions(coproc_core_small PUBLIC COPROC_JSON_ARENA_BYTES=4096)
target_compile_options(coproc_core_small PRIVATE ${COPROC_FLAGS})
add_executable(coproc_tests_small ${COPROC_TEST_SOURCES})
target_link_libraries(coproc_tests_small PRIVATE coproc_core_small Threads::Threads)
target_compile_options(coproc_tests_small PRIVATE -Wall -Wextra -Werror)

# The core on a fake body, speaking on a pseudo-terminal: what robotd and coproc_tool.py check
# run against before the board exists.
add_executable(coproc_pty host/coproc_pty.cpp)
target_link_libraries(coproc_pty PRIVATE coproc_core)
# `--bmi270`: the real IMU driver and fusion on the tests' simulated chip.
target_include_directories(coproc_pty PRIVATE test)
target_compile_options(coproc_pty PRIVATE ${COPROC_FLAGS})

# The diagnostic build of the frame's stages (COPROC_DIAG_FRAME_STAGES, coproc_config.h, coproc.md
# §6.6): the whole suite on it, so the stamps change nothing else, and a pty that reports `diag`.
add_library(coproc_core_diag STATIC ${COPROC_CORE_SOURCES})
target_include_directories(coproc_core_diag PUBLIC core third_party/ArduinoJson)
target_compile_definitions(coproc_core_diag PUBLIC COPROC_DIAG_FRAME_STAGES=1)
target_compile_options(coproc_core_diag PRIVATE ${COPROC_FLAGS})
add_executable(coproc_tests_diag ${COPROC_TEST_SOURCES})
target_link_libraries(coproc_tests_diag PRIVATE coproc_core_diag Threads::Threads)
target_compile_options(coproc_tests_diag PRIVATE -Wall -Wextra -Werror)
add_executable(coproc_pty_diag host/coproc_pty.cpp)
target_link_libraries(coproc_pty_diag PRIVATE coproc_core_diag)
target_include_directories(coproc_pty_diag PRIVATE test)
target_compile_options(coproc_pty_diag PRIVATE ${COPROC_FLAGS})

enable_testing()
add_test(NAME coproc_tests COMMAND coproc_tests)
add_test(NAME coproc_tests_small_arena COMMAND coproc_tests_small)
add_test(NAME coproc_tests_diag COMMAND coproc_tests_diag)
