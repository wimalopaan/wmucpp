CXX ?= g++
CPPFLAGS += -I. -I.. -I../../../include_stm32 -I../../../include0 -DWAVESHARE_V4 -DCRSF_ADDRESS=192
CXXFLAGS += -std=c++26 -O2 -Wall -Wextra

TEST_BINARIES = build/storage-format-test build/schottel-mapping-test build/watchdog-counters-test build/packet-relay-test

.PHONY: check clean
check: $(TEST_BINARIES)
	./build/storage-format-test
	./build/schottel-mapping-test
	./build/watchdog-counters-test
	./build/packet-relay-test

build/storage-format-test: storage_format.cc ../storage_format.h ../eeprom.h
	mkdir -p build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< -o $@

build/schottel-mapping-test: schottel_mapping.cc ../schottel_mapping.h ../output_servo.h ../iservo.h ../eeprom.h
	mkdir -p build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< -o $@

build/watchdog-counters-test: watchdog_counters.cc ../../../include_stm32/watchdog_counters.h
	mkdir -p build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< -o $@

build/packet-relay-test: packet_relay.cc ../../../include_stm32/rc/package_relay_3.h relay_mocks/usart_2.h relay_mocks/rc/rc_2.h relay_mocks/rc/crsf_2.h
	mkdir -p build
	$(CXX) -Irelay_mocks $(CPPFLAGS) $(CXXFLAGS) $< -o $@

clean:
	$(RM) -r -- build
