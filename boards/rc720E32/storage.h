#pragma once

#include <cstddef>
#include <cstdint>
#include <utility>

#include "mcu/eeprom.h"
#include "storage_format.h"

struct Storage {
    using Format = EEPromStorageFormat;
    using Record = Format::Record;

    enum class LoadResult : uint8_t { Valid, Legacy, Defaulted };

    static const Record eeprom_flash;
    __attribute__((aligned(8)))
    static inline EEProm eeprom;
    static Record saveRecord;
    static inline LoadResult loadResult{LoadResult::Defaulted};

    static inline uint32_t readWord(const volatile uint8_t* const flash, const std::size_t offset) {
        uint32_t value = 0;
        for (uint8_t i = 0; i < 4; ++i) {
            value |= uint32_t{flash[offset + i]} << (8 * i);
        }
        return value;
    }
    static inline LoadResult init() {
        const auto* const flash = reinterpret_cast<const volatile uint8_t*>(&eeprom_flash);
        if (readWord(flash, offsetof(Record, magic)) == Format::magic) {
            const uint32_t version = readWord(flash, offsetof(Record, version));
            const uint32_t length = readWord(flash, offsetof(Record, length));
            const uint32_t storedCrc = readWord(flash, offsetof(Record, crc));
            if ((version == Format::version) && (length == sizeof(EEProm))) {
                auto* const ram = reinterpret_cast<uint8_t*>(&eeprom);
                for (std::size_t i = 0; i < sizeof(EEProm); ++i) {
                    ram[i] = flash[offsetof(Record, config) + i];
                }
                if (storedCrc == Format::checksum(eeprom)) {
                    return loadResult = LoadResult::Valid;
                }
            }
            reset();
            return loadResult = LoadResult::Defaulted;
        }

        auto* const ram = reinterpret_cast<uint8_t*>(&eeprom);
        for (std::size_t i = 0; i < sizeof(EEProm); ++i) {
            ram[i] = flash[i];
        }
        if (Format::validLegacy(eeprom)) {
            return loadResult = LoadResult::Legacy;
        }
        reset();
        return loadResult = LoadResult::Defaulted;
    }
    static inline void reset() {
        eeprom = EEProm{};
    }
    static inline std::pair<bool, uint8_t> save() {
        saveRecord = Format::makeRecord(eeprom);
        return Mcu::Stm32::savecfg(saveRecord, eeprom_flash);
    }
};

__attribute__((__section__(".eeprom"), used))
inline const Storage::Record Storage::eeprom_flash = Storage::Format::defaultRecord();
inline Storage::Record Storage::saveRecord{};
