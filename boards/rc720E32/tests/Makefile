CXX ?= g++
CPPFLAGS += -I. -I.. -I../../../include_stm32 -I../../../include0 -DWAVESHARE_V4 -DCRSF_ADDRESS=192
CXXFLAGS += -std=c++26 -O2 -Wall -Wextra

TEST_BINARIES = build/storage-format-test build/schottel-mapping-test build/output-servo-test \
	build/output-selectors-test build/output-selectors-extra-test \
	build/watchdog-counters-test build/packet-relay-test

.PHONY: check clean
check: $(TEST_BINARIES)
	./build/storage-format-test
	./build/schottel-mapping-test
	./build/output-servo-test
	./build/output-selectors-test
	./build/output-selectors-extra-test
	./build/watchdog-counters-test
	./build/packet-relay-test

build/storage-format-test: storage_format.cc ../storage_format.h ../eeprom.h
	mkdir -p build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< -o $@

build/schottel-mapping-test: schottel_mapping.cc ../schottel_mapping.h ../output_servo.h ../../../include_stm32/output_dispatch.h ../eeprom.h ../../../include_stm32/meta.h
	mkdir -p build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< -o $@

build/output-servo-test: output_servo.cc ../output_servo.h ../../../include_stm32/output_dispatch.h ../schottel_mapping.h ../../../include_stm32/meta.h
	mkdir -p build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< -o $@

build/output-selectors-extra-test: CPPFLAGS += -DUSE_EXTRA_FORWARDS
build/output-selectors-test build/output-selectors-extra-test: output_selectors.cc ../output_aux.h ../output_esc.h ../output_relay.h ../../../include_stm32/output_dispatch.h ../../../include_stm32/meta.h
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
