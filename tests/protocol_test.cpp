#include "../esp32_bme_logger/protocol.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>

int main() {
    uint8_t read[] = {6, 1, 7, 0};
    assert(validateRequest(read, sizeof(read)) == PERR_NONE);
    read[2] ^= 1;
    assert(validateRequest(read, sizeof(read)) == PERR_CHECKSUM);
    const uint8_t shortPacket[] = {6, 1};
    assert(validateRequest(shortPacket, sizeof(shortPacket)) == PERR_LENGTH);
    const uint8_t legacyRead[] = {6, 3, 0, 0, 9, 0};
    assert(validateRequest(legacyRead, sizeof(legacyRead)) == PERR_NONE);
    const uint8_t wrongAck[] = {5, 1, 6, 0};
    assert(validateRequest(wrongAck, sizeof(wrongAck)) == PERR_NO_ACK);
    const uint8_t sentinel[] = {6, 5, 11, 0};
    assert(validateRequest(sentinel, sizeof(sentinel)) == PERR_UNK_COMMAND);
    const uint8_t reserved[] = {6, 0, 6, 0};
    assert(validateRequest(reserved, sizeof(reserved)) == PERR_UNK_COMMAND);

    uint8_t set[] = {6, 6, 0, 0, 0, 0};
    for (uint16_t value : {uint16_t(0), uint16_t(60), uint16_t(3600), uint16_t(3601)}) {
        put16(set + 2, value);
        put16(set + 4, checksum(set, 4));
        assert(validateRequest(set, sizeof(set)) ==
            (value >= 1 && value <= 3600 ? PERR_NONE : PERR_COUNT_RANGE));
    }

    uint8_t reboot[] = {6, 7, 0, 0, 13, 0};
    assert(validateRequest(reboot, sizeof(reboot)) == PERR_REBOOT_ZERO);
    put16(reboot + 2, 1);
    put16(reboot + 4, checksum(reboot, 4));
    assert(validateRequest(reboot, sizeof(reboot)) == PERR_NONE);

    uint8_t response[10] = {6, 3};
    put16(response + 2, uint16_t(int16_t(-55)));
    put16(response + 4, 487);
    put16(response + 6, 7601);
    put16(response + 8, checksum(response, 8));
    // Golden frame is decoded independently by the Python test suite.
    for (uint8_t byte : response) std::printf("%02x", byte);
    std::puts("");
}
