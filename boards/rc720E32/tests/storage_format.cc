#include <cassert>

#include "storage_format.h"

static_assert(EEPromStorageFormat::checksum(EEProm{}) == 0xb9748d33u);

int main() {
    const EEProm defaults{};
    const auto record = EEPromStorageFormat::makeRecord(defaults);
    assert(EEPromStorageFormat::valid(record));

    auto corrupted = record;
    ++corrupted.config.fbservos[1].ki;
    assert(!EEPromStorageFormat::valid(corrupted));

    corrupted = record;
    ++corrupted.config.telemetry_mode;
    assert(!EEPromStorageFormat::valid(corrupted));

    corrupted = record;
    ++corrupted.version;
    assert(!EEPromStorageFormat::valid(corrupted));

    corrupted = record;
    ++corrupted.length;
    assert(!EEPromStorageFormat::valid(corrupted));

    corrupted = record;
    ++corrupted.magic;
    assert(!EEPromStorageFormat::valid(corrupted));

    assert(EEPromStorageFormat::validLegacy(defaults));
    auto invalidLegacy = defaults;
    invalidLegacy.switches[0].name.fill('A');
    assert(!EEPromStorageFormat::validLegacy(invalidLegacy));
}
