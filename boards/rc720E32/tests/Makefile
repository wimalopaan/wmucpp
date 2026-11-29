CXX ?= g++
CPPFLAGS += -I. -I.. -I../../../include_stm32 -I../../../include0 -DWAVESHARE_V4 -DCRSF_ADDRESS=192
CXXFLAGS += -std=c++26 -O2 -Wall -Wextra

TEST_BINARY = build/storage-format-test

.PHONY: check clean
check: $(TEST_BINARY)
	./$(TEST_BINARY)

$(TEST_BINARY): storage_format.cc ../storage_format.h ../eeprom.h
	mkdir -p build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< -o $@

clean:
	$(RM) -r -- build
