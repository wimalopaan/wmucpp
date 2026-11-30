#include <cassert>

#include "watchdog_counters.h"

int main() {
    using WatchdogCounters::Counts;
    using WatchdogCounters::update;

    auto counts = update(Counts{12, 34}, false, true, false);
    assert(counts.pin == 13 && counts.watchdog == 34);
    counts = update(counts, false, false, true);
    assert(counts.pin == 13 && counts.watchdog == 35);
    counts = update(counts, false, true, true);
    assert(counts.pin == 14 && counts.watchdog == 36);
    counts = update(Counts{254, 255}, false, true, true);
    assert(counts.pin == 255 && counts.watchdog == 255);
    counts = update(counts, false, true, true);
    assert(counts.pin == 255 && counts.watchdog == 255);
    counts = update(counts, true, true, true);
    assert(counts.pin == 0 && counts.watchdog == 0);
}
