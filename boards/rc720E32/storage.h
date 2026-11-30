#pragma once

#include <cstddef>
#include <cstdint>
#include <utility>

#include "mcu/eeprom.h"
#include "storage_format.h"

struct Storage {
    using Format = EEPromStorageFormat;
    using Record = Format::Record;

    using LoadResult = Format::LoadResult;

    static const Record eeprom_flash;
    __attribute__((aligned(8)))
    static inline EEProm eeprom;
    static Record saveRecord;
    static inline LoadResult loadResult{LoadResult::Defaulted};

    static inline LoadResult init() {
        const auto* const flash = reinterpret_cast<const volatile uint8_t*>(&eeprom_flash);
        return loadResult = Format::load(flash, eeprom);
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
