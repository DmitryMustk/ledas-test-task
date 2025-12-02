CXX      := g++
CXXFLAGS := -std=c++17 -Wall -Wextra -Wpedantic -O2
LDFLAGS  := -lgtest -lgtest_main -pthread

TARGET_DIR := build
TARGET     := $(TARGET_DIR)/test_segments
TEST_SRC   := test/test_intersection.cpp

all: $(TARGET)

$(TARGET): $(TEST_SRC) ledas_geom.h | $(TARGET_DIR)
	$(CXX) $(CXXFLAGS) $(TEST_SRC) -o $(TARGET) $(LDFLAGS)

$(TARGET_DIR):
	mkdir -p $(TARGET_DIR)

clean:
	rm -rf $(TARGET_DIR)
