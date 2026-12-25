CXX = g++
CXXFLAGS = -std=c++17 -O2 -Wall -Wextra -I include -I ../hil_transport/include -I ../hil_core/include
LDFLAGS = -lpthread

SRC_DIR = src
INC_DIR = include
TEST_DIR = test
BUILD_DIR = build

TRANSPORT_SRC = ../hil_transport/src/udp_transport.cpp
CORE_SRC = ../hil_core/src/vehicle_model.cpp

SRCS = $(wildcard $(SRC_DIR)/*.cpp)
OBJS = $(patsubst $(SRC_DIR)/%.cpp,$(BUILD_DIR)/%.o,$(SRCS))

TARGET = $(BUILD_DIR)/orin8g_in_loop
TEST_TARGET = $(BUILD_DIR)/test_local_path

all: $(TARGET) $(TEST_TARGET)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/%.o: $(SRC_DIR)/%.cpp | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(TARGET): $(OBJS) $(BUILD_DIR)/udp_transport.o $(BUILD_DIR)/vehicle_model.o
	$(CXX) $(CXXFLAGS) $^ -o $@ $(LDFLAGS)

$(BUILD_DIR)/udp_transport.o: $(TRANSPORT_SRC) | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(BUILD_DIR)/vehicle_model.o: $(CORE_SRC) | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(TEST_TARGET): $(TEST_DIR)/test_local_path.cpp $(BUILD_DIR)/local_path.o | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $^ -o $@

test: $(TEST_TARGET)
	./$(TEST_TARGET)

clean:
	rm -rf $(BUILD_DIR)

.PHONY: all test clean
