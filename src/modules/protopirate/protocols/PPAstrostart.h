#pragma once
/**
 * @file PPAstrostart.h
 * @brief AstroStart 2000 car remote-start keyfob decoder.
 *
 * OOK PPM: constant mark; the GAP after each pulse carries the bit
 * (short ~326us = 0, long ~526us = 1). 52-bit fixed frame validated by an
 * inverted-button byte + a 4-bit nibble-sum checksum over the 32-bit ID.
 * Decode-only (upstream encoder is a stub). Carrier ~372.4MHz (tune manually).
 * Ported from Valkyrie astrostart.c (itself from rtl_433 astrostart_2000).
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPAstrostart : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Astrostart";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {TE_SHORT, TE_LONG, 120, FRAME_BITS};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        switch (parserStep_) {
        case StepReset:
            if (level && duration >= PULSE_MIN && duration <= PULSE_MAX) {
                decodeData_ = 0;
                decodeCountBit_ = 0;
                parserStep_ = StepCheckGap;
            }
            break;

        case StepCheckGap:
            if (level) {
                // Another pulse: validate its width, else finalize/drop.
                if (duration < PULSE_MIN || duration > PULSE_MAX) {
                    bool found = finalize();
                    parserStep_ = StepReset;
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    if (found) return true;
                }
            } else {
                if (duration < GAP_MIN) {
                    parserStep_ = StepReset;
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                } else if (duration >= GAP_MAX) {
                    bool found = finalize();
                    parserStep_ = StepReset;
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    if (found) return true;
                } else {
                    uint8_t bit = (duration < GAP_MID) ? 0 : 1;
                    if (decodeCountBit_ >= 64) {
                        parserStep_ = StepReset;
                        decodeData_ = 0;
                        decodeCountBit_ = 0;
                    } else {
                        addBit(bit);
                    }
                }
            }
            break;
        }
        return false;
    }

private:
    static constexpr uint32_t TE_SHORT   = 326;
    static constexpr uint32_t TE_LONG    = 526;
    static constexpr uint32_t GAP_MID    = 426;
    static constexpr uint32_t GAP_MIN    = 150;
    static constexpr uint32_t GAP_MAX    = 750;
    static constexpr uint32_t PULSE_MIN  = 120;
    static constexpr uint32_t PULSE_MAX  = 900;
    static constexpr uint32_t FRAME_BITS = 52;

    enum { StepReset = 0, StepCheckGap };

    // Validate the 52-bit frame and fill result_. Returns true on pass.
    bool finalize() {
        if (decodeCountBit_ != FRAME_BITS) return false;
        uint64_t data = decodeData_;

        uint8_t bytes[7];
        bytes[0] = (uint8_t)(data >> 44); // button
        bytes[1] = (uint8_t)(data >> 36); // ~button
        bytes[2] = (uint8_t)(data >> 28); // id[31..24]
        bytes[3] = (uint8_t)(data >> 20); // id[23..16]
        bytes[4] = (uint8_t)(data >> 12); // id[15..8]
        bytes[5] = (uint8_t)(data >> 4);  // id[7..0]
        uint8_t rxChecksum = (uint8_t)(data & 0x0F);

        if (bytes[0] != (uint8_t)(~bytes[1] & 0xFF)) return false;

        uint8_t expected = 0;
        for (int i = 2; i < 6; i++) {
            expected = (expected + (bytes[i] >> 4)) & 0x0F;
            expected = (expected + bytes[i]) & 0x0F;
        }
        if (expected != rxChecksum) return false;

        uint32_t serial = ((uint32_t)bytes[2] << 24) | ((uint32_t)bytes[3] << 16) |
                          ((uint32_t)bytes[4] << 8) | (uint32_t)bytes[5];

        result_.data = data;
        result_.dataBits = FRAME_BITS;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = serial;
        result_.button = bytes[0];
        result_.counter = 0;
        result_.crc = rxChecksum;
        result_.crcValid = true;
        result_.encrypted = false;
        result_.canEmulate = false;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPAstrostart)
