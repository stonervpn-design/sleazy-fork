#pragma once
/**
 * @file PPCompustar.h
 * @brief Compustar 1WG3R / 1WAMR-1900 car remote decoder.
 *
 * OOK PWM: short mark ~708us = bit 1, long mark ~1076us = bit 0.
 * 36-bit fixed code (no rolling counter). Validated by MIC (inverted button
 * byte) + ID/unknown-field sanity. Decode-only (upstream encoder is a stub).
 * Ported from Valkyrie compustar.c (itself from rtl_433 compustar_1wg3r).
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPCompustar : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Compustar";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {TE_SHORT, TE_LONG, TE_DELTA, BIT_COUNT};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        switch (parserStep_) {
        case StepReset:
            if (level && duration >= PULSE_MIN && duration <= PULSE_MAX) {
                decodeData_ = 0;
                decodeCountBit_ = 0;
                addBit((duration < MID) ? 1 : 0);
                parserStep_ = StepData;
            }
            break;

        case StepData:
            if (level) {
                if (duration < PULSE_MIN || duration > PULSE_MAX) {
                    parserStep_ = StepReset;
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    break;
                }
                if (decodeCountBit_ >= MAX_BITS) {
                    parserStep_ = StepReset;
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    break;
                }
                addBit((duration < MID) ? 1 : 0);
            } else {
                if (duration >= GAP_END) {
                    bool found = processFrame();
                    parserStep_ = StepReset;
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    if (found) return true;
                }
                // short gaps = normal inter-pulse spacing: ignore
            }
            break;
        }
        return false;
    }

private:
    static constexpr uint32_t TE_SHORT  = 708;
    static constexpr uint32_t TE_LONG   = 1076;
    static constexpr uint32_t TE_DELTA  = 250;
    static constexpr uint32_t PULSE_MIN = 400;
    static constexpr uint32_t PULSE_MAX = 1330;
    static constexpr uint32_t GAP_END   = 1400;
    static constexpr uint32_t MID       = (TE_SHORT + TE_LONG) / 2; // 892
    static constexpr uint32_t BIT_COUNT = 36;
    static constexpr uint32_t MAX_BITS  = 40;

    enum { StepReset = 0, StepData };

    // Parse the 36-bit frame; returns true if MIC + sanity checks pass.
    bool processFrame() {
        uint16_t count = (uint16_t)decodeCountBit_;
        // rtl_433 accepts >= 35 bits; the final z bit is always 0, so append it.
        if (count == 35) {
            decodeData_ <<= 1;
            count = 36;
        }
        if (count != BIT_COUNT) return false;

        uint64_t data = decodeData_ & 0xFFFFFFFFFULL; // 36 bits

        uint16_t id = (uint16_t)((data >> 20) & 0xFFFF);
        if (id == 0x0000 || id == 0xFFFF) return false;
        if (((data >> 17) & 0x7) != 0x7) return false; // 3-bit unknown must be 0b111

        uint8_t buttonInverse = (uint8_t)((data >> 9) & 0xFF);
        uint8_t button        = (uint8_t)((data >> 1) & 0xFF);
        if ((uint8_t)(~buttonInverse) != button) return false; // MIC

        result_.data = data;
        result_.dataBits = BIT_COUNT;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = id;
        result_.button = button;
        result_.counter = 0;      // fixed code
        result_.crcValid = true;  // MIC validated
        result_.encrypted = false;
        result_.canEmulate = false;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPCompustar)
