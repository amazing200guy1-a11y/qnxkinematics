QCC       ?= qcc
QNX_ARCH  ?= gcc_ntox86_64
CXX       ?= g++

STD_FLAGS := -std=c++17 -O3 -Wall -Wextra -Werror
QCC_FLAGS := -V$(QNX_ARCH) $(STD_FLAGS) -D__QNXNTO__

ifeq ($(OS),Windows_NT)
	EXE := .exe
	MKDIR_BUILD = if not exist build mkdir build
	RM_BUILD = if exist build rmdir /s /q build
else
	EXE :=
	MKDIR_BUILD = mkdir -p build
	RM_BUILD = rm -rf build
endif

HOST_BIN      := build/qnx_kinematics$(EXE)
HOST_TEST_BIN := build/qnx_kinematics_test$(EXE)
QNX_BIN       := build/qnx_kinematics_qnx8

.PHONY: all host qnx test clean

all: host

host: $(HOST_BIN)

$(HOST_BIN): src/qnx_kinematics.cpp src/qnx_kinematics.hpp
	$(MKDIR_BUILD)
	$(CXX) $(STD_FLAGS) src/qnx_kinematics.cpp -o $(HOST_BIN)

$(HOST_TEST_BIN): src/qnx_kinematics.cpp src/qnx_kinematics.hpp test/qnx_kinematics_test.cpp
	$(MKDIR_BUILD)
	$(CXX) $(STD_FLAGS) -DQNXKINEMATICS_NO_MAIN src/qnx_kinematics.cpp test/qnx_kinematics_test.cpp -o $(HOST_TEST_BIN)

qnx: src/qnx_kinematics.cpp src/qnx_kinematics.hpp
	$(MKDIR_BUILD)
	$(QCC) $(QCC_FLAGS) src/qnx_kinematics.cpp -o $(QNX_BIN)

test: $(HOST_TEST_BIN)
	./$(HOST_TEST_BIN)

clean:
	$(RM_BUILD)
