#pragma once
#include <stdint.h>
#include <stddef.h>

enum PACKET_COMMANDS : uint8_t {
    PCOMMAND_RESERVED = 0,
    PCOMMAND_STATUS = 1,
    PCOMMAND_UPTIME = 2,
    PCOMMAND_READ_BME_VALS = 3,
    PCOMMAND_READ_LAST_ERR = 4,
    PCOMMAND_NUM_READ_COMMANDS = 5, // Sentinel, not a wire command.
    PCOMMAND_SET_THP_UPDATE_TIME = 6,
    PCOMMAND_REBOOT = 7
};

enum PACKET_ERRORS : uint8_t {
    PERR_NONE = 0,
    PERR_UNK_COMMAND = 1,
    PERR_CHECKSUM = 2,
    PERR_NO_ACK = 3,
    PERR_COUNT_RANGE = 4,
    PERR_REBOOT_ZERO = 5,
    PERR_LENGTH = 6,
    PERR_NO_SAMPLE = 7
};

// Sticky device error register, cleared only by reboot.
enum DEVICE_ERRORS : uint16_t {
    ERR_BME_INIT       = 0x0001,
    ERR_BME_READ       = 0x0002,
    ERR_WIFI_CONFIG    = 0x0004,
    ERR_WIFI_OFFLINE   = 0x0008,
    ERR_UDP            = 0x0010,
    ERR_BAD_PACKET     = 0x0020,
    ERR_WATCHDOG_RESET = 0x0040,
    ERR_I2C_INIT       = 0x0080
};

constexpr uint8_t ACK_BYTE = 0x06;
constexpr uint8_t NACK_BYTE = 0x15;
constexpr uint16_t UDP_LISTEN_PORT = 8225;
constexpr size_t VERSION_STRLEN = 9;
constexpr size_t MAX_PACKET_SIZE = 64;
constexpr uint16_t MAX_UPDATE_S = 3600;

inline uint16_t get16(const uint8_t *p) {
    return uint16_t(p[0]) | (uint16_t(p[1]) << 8);
}

inline void put16(uint8_t *p, uint16_t v) {
    p[0] = uint8_t(v);
    p[1] = uint8_t(v >> 8);
}

inline void put32(uint8_t *p, uint32_t v) {
    put16(p, uint16_t(v));
    put16(p + 2, uint16_t(v >> 16));
}

inline uint16_t checksum(const uint8_t *p, size_t size) {
    uint16_t sum = 0;
    for (size_t i = 0; i < size; ++i) sum += p[i];
    return sum;
}

inline PACKET_ERRORS validateRequest(const uint8_t *p, size_t size) {
    if (size < 4 || size > MAX_PACKET_SIZE) return PERR_LENGTH;
    if (p[0] != ACK_BYTE) return PERR_NO_ACK;
    if (checksum(p, size - 2) != get16(p + size - 2)) return PERR_CHECKSUM;

    switch (p[1]) {
        case PCOMMAND_STATUS:
        case PCOMMAND_UPTIME:
        case PCOMMAND_READ_BME_VALS:
        case PCOMMAND_READ_LAST_ERR:
            // Standard reads have no payload; accept legacy two zero bytes too.
            if (size == 4 || (size == 6 && get16(p + 2) == 0)) return PERR_NONE;
            return PERR_LENGTH;
        case PCOMMAND_SET_THP_UPDATE_TIME:
            if (size != 6) return PERR_LENGTH;
            if (get16(p + 2) == 0 || get16(p + 2) > MAX_UPDATE_S)
                return PERR_COUNT_RANGE;
            return PERR_NONE;
        case PCOMMAND_REBOOT:
            if (size != 6) return PERR_LENGTH;
            return get16(p + 2) ? PERR_NONE : PERR_REBOOT_ZERO;
        default:
            return PERR_UNK_COMMAND;
    }
}
