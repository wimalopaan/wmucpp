#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "eeprom.h"

struct EEPromStorageFormat {
    static inline constexpr uint32_t magic = 0xa5c35a96;
    static inline constexpr uint32_t legacyVersion = 1;
#ifdef WAVESHARE_V4
    static inline constexpr uint32_t version = 2;
    static inline constexpr std::size_t legacySize = offsetof(EEProm, schottelServoMapping);
    static_assert(legacySize + sizeof(EEProm::schottelServoMapping) == sizeof(EEProm));
#else
    static inline constexpr uint32_t version = 1;
    static inline constexpr std::size_t legacySize = sizeof(EEProm);
#endif
    static inline constexpr std::size_t paddingSize = 8 - (sizeof(EEProm) % 8);
    static inline constexpr std::size_t legacyPaddingSize = 8 - (legacySize % 8);

    enum class LoadResult : uint8_t { Valid, Legacy, Defaulted };

    struct Record {
        uint32_t magic;
        uint32_t version;
        uint32_t length;
        uint32_t crc;
        EEProm config;
        std::array<uint8_t, paddingSize> padding{};
    };
    static_assert(std::is_trivially_copyable_v<EEProm>);
    static_assert(offsetof(Record, config) == 16);
    static_assert(sizeof(Record) % 8 == 0);
    static_assert(sizeof(Record) <= 2048);

    static constexpr uint32_t crcByte(uint32_t crc, const uint8_t byte) {
        crc ^= byte;
        for (uint8_t bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
        }
        return crc;
    }
    static constexpr uint32_t crcWord(uint32_t crc, const uint32_t word) {
        for (uint8_t i = 0; i < 4; ++i) {
            crc = crcByte(crc, static_cast<uint8_t>(word >> (8 * i)));
        }
        return crc;
    }
    template<typename T>
    static constexpr uint32_t crcValue(uint32_t crc, const T value) {
        using unsigned_type = std::make_unsigned_t<T>;
        const unsigned_type raw = static_cast<unsigned_type>(value);
        for (std::size_t i = 0; i < sizeof(T); ++i) {
            crc = crcByte(crc, static_cast<uint8_t>(raw >> (8 * i)));
        }
        return crc;
    }
    static constexpr uint32_t checksumForVersion(const EEProm& config, const bool legacy) {
        uint32_t crc = 0xffffffffu;
        crc = crcWord(crc, magic);
        crc = crcWord(crc, legacy ? legacyVersion : version);
        crc = crcWord(crc, legacy ? legacySize : sizeof(EEProm));
        const auto add = [&crc](const auto value) {
            crc = crcValue(crc, value);
        };
        if (legacy) {
            config.visitPersistentFieldsV1(add);
        }
        else {
            config.visitPersistentFields(add);
        }
        const auto padding = legacy ? legacyPaddingSize : paddingSize;
        for (std::size_t i = 0; i < padding; ++i) {
            crc = crcByte(crc, 0);
        }
        return ~crc;
    }
    static constexpr uint32_t checksum(const EEProm& config) {
        return checksumForVersion(config, false);
    }
    static constexpr uint32_t legacyChecksum(const EEProm& config) {
        return checksumForVersion(config, true);
    }
    static constexpr Record makeRecord(const EEProm& config) {
        return {magic, version, sizeof(EEProm), checksum(config), config, {}};
    }
    static constexpr bool valid(const Record& record) {
        return (record.magic == magic) &&
               (record.version == version) &&
               (record.length == sizeof(EEProm)) &&
               (record.crc == checksum(record.config));
    }
    static consteval Record defaultRecord() {
        return makeRecord(EEProm{});
    }
    static inline bool validLegacy(const EEProm& config) {
        for (const auto& sw : config.switches) {
            bool terminated = false;
            for (const char raw : sw.name) {
                const uint8_t c = static_cast<uint8_t>(raw);
                if (c == 0) {
                    terminated = true;
                    break;
                }
                if ((c < 0x20) || (c > 0x7e)) {
                    return false;
                }
            }
            if (!terminated) {
                return false;
            }
        }
        return true;
    }

    static uint32_t readWord(const volatile uint8_t* flash, const std::size_t offset) {
        uint32_t value = 0;
        for (uint8_t i = 0; i < 4; ++i) {
            value |= uint32_t{flash[offset + i]} << (8 * i);
        }
        return value;
    }

    static LoadResult load(const volatile uint8_t* flash, EEProm& config) {
        config = EEProm{};
        const uint32_t storedMagic = readWord(flash, offsetof(Record, magic));
        const uint32_t storedVersion = readWord(flash, offsetof(Record, version));
        const uint32_t length = readWord(flash, offsetof(Record, length));
        if (storedMagic == magic) {
            const bool current = storedVersion == version && length == sizeof(EEProm);
#ifdef WAVESHARE_V4
            const bool old = storedVersion == legacyVersion && length == legacySize;
#else
            const bool old = false;
#endif
            if (current || old) {
                auto* const ram = reinterpret_cast<uint8_t*>(&config);
                for (std::size_t i = 0; i < length; ++i) {
                    ram[i] = flash[offsetof(Record, config) + i];
                }
                const uint32_t expected = old ? legacyChecksum(config) : checksum(config);
                if (readWord(flash, offsetof(Record, crc)) == expected) {
                    return old ? LoadResult::Legacy : LoadResult::Valid;
                }
            }
            config = EEProm{};
            return LoadResult::Defaulted;
        }
        // A damaged record header must not be interpreted as a raw configuration.
        if ((storedVersion == version && length == sizeof(EEProm)) ||
            (storedVersion == legacyVersion && length == legacySize)) {
            return LoadResult::Defaulted;
        }
        auto* const ram = reinterpret_cast<uint8_t*>(&config);
        for (std::size_t i = 0; i < legacySize; ++i) {
            ram[i] = flash[i];
        }
        if (validLegacy(config)) {
            return LoadResult::Legacy;
        }
        config = EEProm{};
        return LoadResult::Defaulted;
    }
};
