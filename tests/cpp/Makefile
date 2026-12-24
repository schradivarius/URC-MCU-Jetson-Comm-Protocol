# tests/cpp/Makefile -- native build of the firmware's portable core.
#
# These tests compile the SAME rover_protocol.* and rover_controller.* sources
# that the Teensy build compiles. There is no mock or reimplementation of the
# safety logic: what is tested here is what gets flashed.
#
#   make          build both suites
#   make test     build and run them
#   make clean
#
# Needs nothing but a C++17 compiler. No Teensyduino, no board, no install.

CXX      ?= g++
CXXFLAGS ?= -std=c++17 -Wall -Wextra -Werror -O1 -g
SRC_DIR   = ../../firmware/src
BUILD_DIR = build

CORE = $(SRC_DIR)/rover_protocol.cpp $(SRC_DIR)/rover_controller.cpp \
       $(SRC_DIR)/rover_drive.cpp $(SRC_DIR)/rover_drive_sim.cpp \
       $(SRC_DIR)/rover_encoder.cpp $(SRC_DIR)/rover_steer_sim.cpp \
       $(SRC_DIR)/rover_feedback_faults.cpp $(SRC_DIR)/rover_serial.cpp \
       $(SRC_DIR)/rover_estop.cpp $(SRC_DIR)/rover_health.cpp \
       $(SRC_DIR)/rover_core.cpp $(SRC_DIR)/rover_devices.cpp \
       $(SRC_DIR)/rover_sim_devices.cpp
# Listed so that editing only a header (e.g. a constant in rover_config.h)
# still triggers a rebuild instead of silently testing the old binaries.
HDRS = $(SRC_DIR)/rover_config.h $(SRC_DIR)/rover_protocol.h \
       $(SRC_DIR)/rover_controller.h $(SRC_DIR)/rover_drive.h \
       $(SRC_DIR)/rover_drive_sim.h $(SRC_DIR)/rover_encoder.h \
       $(SRC_DIR)/rover_steer_sim.h $(SRC_DIR)/rover_feedback_faults.h \
       $(SRC_DIR)/rover_serial.h $(SRC_DIR)/rover_estop.h \
       $(SRC_DIR)/rover_health.h $(SRC_DIR)/rover_core.h \
       $(SRC_DIR)/rover_devices.h $(SRC_DIR)/rover_sim_devices.h
BINS = $(BUILD_DIR)/test_protocol $(BUILD_DIR)/test_controller \
       $(BUILD_DIR)/test_drive $(BUILD_DIR)/test_drive_sim \
       $(BUILD_DIR)/test_encoder $(BUILD_DIR)/test_steer_sim \
       $(BUILD_DIR)/test_feedback_faults $(BUILD_DIR)/test_serial \
       $(BUILD_DIR)/test_estop $(BUILD_DIR)/test_health \
       $(BUILD_DIR)/test_core

.PHONY: all test clean
all: $(BINS)

$(BUILD_DIR):
	@mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/test_protocol: test_protocol.cpp $(CORE) $(HDRS) test_framework.h | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) test_protocol.cpp $(CORE) -o $@

$(BUILD_DIR)/test_controller: test_controller.cpp $(CORE) $(HDRS) test_framework.h | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) test_controller.cpp $(CORE) -o $@

$(BUILD_DIR)/test_drive: test_drive.cpp $(CORE) $(HDRS) test_framework.h | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) test_drive.cpp $(CORE) -o $@

$(BUILD_DIR)/test_drive_sim: test_drive_sim.cpp $(CORE) $(HDRS) test_framework.h | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) test_drive_sim.cpp $(CORE) -o $@

test: $(BINS)
	@fail=0; for t in $(BINS); do ./$$t || fail=1; echo; done; \
	 if [ $$fail -eq 0 ]; then echo "ALL C++ TESTS PASSED"; else echo "C++ TESTS FAILED"; fi; \
	 exit $$fail

clean:
	@rm -rf $(BUILD_DIR)

$(BUILD_DIR)/test_encoder: test_encoder.cpp $(CORE) $(HDRS) test_framework.h | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) test_encoder.cpp $(CORE) -o $@

$(BUILD_DIR)/test_steer_sim: test_steer_sim.cpp $(CORE) $(HDRS) test_framework.h | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) test_steer_sim.cpp $(CORE) -o $@

$(BUILD_DIR)/test_feedback_faults: test_feedback_faults.cpp $(CORE) $(HDRS) test_framework.h | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) test_feedback_faults.cpp $(CORE) -o $@

$(BUILD_DIR)/test_serial: test_serial.cpp $(CORE) $(HDRS) test_framework.h | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) test_serial.cpp $(CORE) -o $@

$(BUILD_DIR)/test_estop: test_estop.cpp $(CORE) $(HDRS) test_framework.h | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) test_estop.cpp $(CORE) -o $@

$(BUILD_DIR)/test_health: test_health.cpp $(CORE) $(HDRS) test_framework.h | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) test_health.cpp $(CORE) -o $@

$(BUILD_DIR)/test_core: test_core.cpp $(CORE) $(HDRS) test_framework.h | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) test_core.cpp $(CORE) -o $@
