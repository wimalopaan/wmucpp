#pragma once

#include "stm32g0xx.h"

// Include in exactly one translation unit per firmware.
struct AssertInfo {
    const char* file;
    const char* function;
    const char* expression;
    int line;
};

volatile AssertInfo assertInfo{};

extern "C" [[noreturn]]
void __assert_func(const char* file, int line,
                   const char* function, const char* expression) {
    __disable_irq();

    assertInfo.file = file;
    assertInfo.function = function;
    assertInfo.expression = expression;
    assertInfo.line = line;

    for (;;) {
        __NOP();
    }
}
