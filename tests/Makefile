CXX      := g++
CXXFLAGS := -std=c++17 -Wall -Wextra -I. -I../src

SRCS := ../src/Stepper.cpp \
        ../src/StepControl.cpp \
        ../src/RotateControl.cpp

.PHONY: all clean

all: run_tests
	./run_tests

run_tests: test_TeensyStep4.cpp $(SRCS) Arduino.h IntervalTimer.h
	$(CXX) $(CXXFLAGS) $(SRCS) test_TeensyStep4.cpp -o run_tests

clean:
	rm -f run_tests
