CXX ?= g++
CXXFLAGS ?= -std=c++23 -O2 -Wall -Wextra -pthread -Iprotocol -Iqno-rail/include

BUILD_DIR := build
DAEMON_BIN := $(BUILD_DIR)/qno-raild
CLIENT_SO := $(BUILD_DIR)/libqnorail.so

DAEMON_SRCS := qno-raild/main.cpp qno-raild/spi_transport.cpp qno-raild/rail_router.cpp
CLIENT_SRCS := qno-rail/src/qno_rail_client.cpp

.PHONY: all clean

all: $(DAEMON_BIN) $(CLIENT_SO)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(DAEMON_BIN): $(DAEMON_SRCS) protocol/rail_protocol.hpp | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $(DAEMON_SRCS) -o $@

$(CLIENT_SO): $(CLIENT_SRCS) protocol/rail_protocol.hpp qno-rail/include/qno_rail_c.h qno-rail/include/qno_rail.hpp | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -fPIC -shared $(CLIENT_SRCS) -o $@

clean:
	rm -rf $(BUILD_DIR)
