# Build and run the flight-core tests on your computer:  make -C firmware/test_host
CXX ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Werror -Wshadow -Wdouble-promotion
CORE := ../lib/core/src
SRCS := test_core.cpp $(CORE)/controller.cpp $(CORE)/estimator.cpp $(CORE)/crsf.cpp $(CORE)/safety.cpp

test: test_core
	./test_core

test_core: $(SRCS) $(wildcard $(CORE)/*.h) ../include/gains_generated.h check.h
	$(CXX) $(CXXFLAGS) -I$(CORE) -I../include -o $@ $(SRCS) -lm

clean:
	rm -f test_core

.PHONY: test clean
