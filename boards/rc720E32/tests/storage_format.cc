#include <cassert>
#include <cstring>

#include "storage_format.h"

using Format = EEPromStorageFormat;
static_assert(Format::legacyChecksum(EEProm{}) == 0xb9748d33u);

static void writeWord(uint8_t* bytes, std::size_t offset, uint32_t value) {
    for (unsigned i = 0; i < 4; ++i) {
        bytes[offset + i] = static_cast<uint8_t>(value >> (8 * i));
    }
}

static void assertDefaultMapping(const EEProm& config) {
    assert(config.schottelServoMapping[0].first == 0);
    assert(config.schottelServoMapping[0].second == 0);
    assert(config.schottelServoMapping[1].first == 1);
    assert(config.schottelServoMapping[1].second == 0);
}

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
    ++corrupted.config.schottelServoMapping[1].second;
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

    EEProm configured{};
    configured.mode = 7;
    configured.servoSettings[1][7].gear = 89;
    configured.fbservos[1].ki = 1234;
    configured.telemetry_mode = 1;
    configured.schottelServoMapping = {{{1, 7}, {0, 3}}};
    auto current = Format::makeRecord(configured);
    EEProm loaded{};
    auto* currentBytes = reinterpret_cast<uint8_t*>(&current);
    assert(Format::load(currentBytes, loaded) == Format::LoadResult::Valid);
    assert(loaded.schottelServoMapping[0].first == 1);
    assert(loaded.schottelServoMapping[0].second == 7);
    assert(loaded.schottelServoMapping[1].second == 3);
    assert(loaded.fbservos[1].ki == 1234);
    current.config.schottelServoMapping[0].second ^= 1;
    assert(Format::load(currentBytes, loaded) == Format::LoadResult::Defaulted);
    assertDefaultMapping(loaded);

    std::array<uint8_t, sizeof(Format::Record)> oldBytes{};
    writeWord(oldBytes.data(), 0, Format::magic);
    writeWord(oldBytes.data(), 4, 1);
    writeWord(oldBytes.data(), 8, Format::legacySize);
    writeWord(oldBytes.data(), 12, Format::legacyChecksum(configured));
    std::memcpy(oldBytes.data() + offsetof(Format::Record, config), &configured, Format::legacySize);
    assert(Format::load(oldBytes.data(), loaded) == Format::LoadResult::Legacy);
    assert(std::memcmp(&loaded, &configured, Format::legacySize) == 0);
    assertDefaultMapping(loaded);
    auto migrated = Format::makeRecord(loaded);
    assert(Format::load(reinterpret_cast<const uint8_t*>(&migrated), loaded) == Format::LoadResult::Valid);
    assert(loaded.servoSettings[1][7].gear == 89);
    assertDefaultMapping(loaded);

    oldBytes[offsetof(Format::Record, config) + offsetof(EEProm, telemetry_mode)] ^= 1;
    assert(Format::load(oldBytes.data(), loaded) == Format::LoadResult::Defaulted);
    oldBytes[offsetof(Format::Record, config) + offsetof(EEProm, telemetry_mode)] ^= 1;
    oldBytes[12] ^= 1;
    assert(Format::load(oldBytes.data(), loaded) == Format::LoadResult::Defaulted);
    assert(loaded.mode == defaults.mode);
    assertDefaultMapping(loaded);
    oldBytes[12] ^= 1;
    oldBytes[0] ^= 1;
    assert(Format::load(oldBytes.data(), loaded) == Format::LoadResult::Defaulted);
    oldBytes[0] ^= 1;
    oldBytes[4] = 3;
    assert(Format::load(oldBytes.data(), loaded) == Format::LoadResult::Defaulted);

    std::array<uint8_t, sizeof(Format::Record)> rawBytes{};
    std::memcpy(rawBytes.data(), &configured, Format::legacySize);
    std::memset(rawBytes.data() + Format::legacySize, 0xff, rawBytes.size() - Format::legacySize);
    assert(Format::load(rawBytes.data(), loaded) == Format::LoadResult::Legacy);
    assert(std::memcmp(&loaded, &configured, Format::legacySize) == 0);
    assertDefaultMapping(loaded);
    rawBytes[offsetof(EEProm, switches)] = 1;
    assert(Format::load(rawBytes.data(), loaded) == Format::LoadResult::Defaulted);
    rawBytes.fill(0xff);
    assert(Format::load(rawBytes.data(), loaded) == Format::LoadResult::Defaulted);
}
