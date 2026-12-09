CXX ?= g++
CPPFLAGS += -I.. -I../../../include_stm32
CXXFLAGS += -std=c++26 -O2 -Wall -Wextra

HEADERS = ../port_aux1.h ../port_aux2.h ../port_bus.h \
	../port_enc1.h ../port_enc2.h ../port_sm1.h ../port_sm2.h \
	../../../include_stm32/output_dispatch.h ../../../include_stm32/meta.h

.PHONY: check clean
check: build/ports-test build/ports-swd-test
	./build/ports-test
	./build/ports-swd-test

build/ports-swd-test: CPPFLAGS += -DUSE_SWD
build/ports-test build/ports-swd-test: ports.cc $(HEADERS)
	mkdir -p build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< -o $@

clean:
	$(RM) -r -- build
