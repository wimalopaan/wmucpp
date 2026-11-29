#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "eeprom.h"

struct EEPromStorageFormat {
    static inline constexpr uint32_t magic = 0xa5c35a96;
    static inline constexpr uint32_t version = 1;
    static inline constexpr std::size_t paddingSize = 8 - (sizeof(EEProm) % 8);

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
    static constexpr uint32_t checksum(const EEProm& config) {
        uint32_t crc = 0xffffffffu;
        crc = crcWord(crc, magic);
        crc = crcWord(crc, version);
        crc = crcWord(crc, sizeof(EEProm));
        const auto add = [&crc](const auto value) {
            crc = crcValue(crc, value);
        };
        config.visitPersistentFields(add);
        for (std::size_t i = 0; i < paddingSize; ++i) {
            crc = crcByte(crc, 0);
        }
        return ~crc;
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
};
