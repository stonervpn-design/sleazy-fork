#pragma once
/**
 * @file PPCame.h
 * @brief CAME gate/remote protocol decoder+encoder (also Prastel / Airforce).
 *
 * Static PWM: te_short=320us, te_long=640us, te_delta=150us.
 * Variants by bit length: 12=CAME, 18=Airforce, 24=CAME24, 25=Prastel25, 42=Prastel42.
 * bit0 = short-LOW + long-HIGH, bit1 = long-LOW + short-HIGH.
 * Ported from Valkyrie came.c (incl. doctor-firmware CAME-12 plausibility gate).
 */

#include "PPProtocol.h"

class PPCame : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "CAME";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {320, 640, 150, 12};
        return t;
    }

    void reset() override {
        resetDecoder();
        headerTe_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_short * 56) < t.te_delta * 63)) {
                headerTe_ = duration;
                parserStep_ = StepFoundStartBit;
            }
            break;

        case StepFoundStartBit:
            if (!level) {
                break;
            } else if (DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                parserStep_ = StepSaveDuration;
                decodeData_ = 0;
                decodeCountBit_ = 0;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepSaveDuration:
            if (!level) {
                if (duration >= (t.te_short * 4)) {
                    parserStep_ = StepFoundStartBit;
                    if ((decodeCountBit_ == t.min_count_bit) ||
                        (decodeCountBit_ == AIRFORCE_COUNT_BIT) ||
                        (decodeCountBit_ == PRASTEL_25_COUNT_BIT) ||
                        (decodeCountBit_ == PRASTEL_42_COUNT_BIT) ||
                        (decodeCountBit_ == CAME_24_COUNT_BIT)) {
                        if (payloadOk(decodeData_, (uint8_t)decodeCountBit_, headerTe_)) {
                            return extractData();
                        }
                    }
                    break;
                }
                teLast_ = duration;
                parserStep_ = StepCheckDuration;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepCheckDuration:
            if (level) {
                if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_long) < t.te_delta)) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if ((DURATION_DIFF(teLast_, t.te_long) < t.te_delta) &&
                           (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else {
                    parserStep_ = StepReset;
                }
            } else {
                parserStep_ = StepReset;
            }
            break;
        }
        return false;
    }

    std::vector<PPPulse> generatePulseData(const PPDecodeResult& r) override {
        std::vector<PPPulse> pulses;
        auto& t = getTiming();
        uint16_t bits = r.dataBits ? r.dataBits : 12;

        // Header gap + start bit
        pulses.push_back({-(int32_t)(t.te_short * 56)});
        pulses.push_back({(int32_t)t.te_short});

        for (int i = (int)bits - 1; i >= 0; i--) {
            if ((r.data >> i) & 1) {        // bit1 = long LOW + short HIGH
                pulses.push_back({-(int32_t)t.te_long});
                pulses.push_back({(int32_t)t.te_short});
            } else {                        // bit0 = short LOW + long HIGH
                pulses.push_back({-(int32_t)t.te_short});
                pulses.push_back({(int32_t)t.te_long});
            }
        }
        pulses.push_back({-(int32_t)(t.te_short * 56)});
        return pulses;
    }

private:
    uint32_t headerTe_ = 0;

    static constexpr uint32_t CAME_24_COUNT_BIT    = 24;
    static constexpr uint32_t PRASTEL_25_COUNT_BIT = 25;
    static constexpr uint32_t PRASTEL_42_COUNT_BIT = 42;
    static constexpr uint32_t AIRFORCE_COUNT_BIT   = 18;

    enum {
        StepReset = 0,
        StepFoundStartBit,
        StepSaveDuration,
        StepCheckDuration,
    };

    // doctor-firmware: reject degenerate/structureless keys.
    static bool keyIsDegenerate(uint64_t data, uint8_t bitCount) {
        if (bitCount == 0) return true;
        if (bitCount > 64) bitCount = 64;
        const uint64_t mask = (bitCount == 64) ? UINT64_MAX : ((1ULL << bitCount) - 1ULL);
        data &= mask;
        if ((data == 0) || (data == mask)) return true;
        if ((data == (0xAAAAAAAAAAAAAAAAULL & mask)) ||
            (data == (0x5555555555555555ULL & mask)))
            return true;
        const uint8_t nibbleCount = (uint8_t)((bitCount + 3U) / 4U);
        uint8_t first = (uint8_t)(data & 0x0FU);
        bool allSame = true;
        uint8_t runNibble = first;
        uint8_t runLen = 1;
        for (uint8_t i = 1; i < nibbleCount; i++) {
            uint8_t nibble = (uint8_t)((data >> (4U * i)) & 0x0FU);
            if (nibble != first) allSame = false;
            if (nibble == runNibble) {
                runLen++;
                if (runLen >= 4) return true;
            } else {
                runNibble = nibble;
                runLen = 1;
            }
        }
        return allSame;
    }

    // doctor-firmware: plausibility gate (CAME-12 is CRC-less + FP-prone).
    static bool payloadOk(uint64_t data, uint8_t bits, uint32_t headerTe) {
        if (keyIsDegenerate(data, bits)) return false;
        if (bits != 12) return true;
        if (headerTe < 320U * 41U) return false;
        uint8_t openNibbles = 0;
        for (uint8_t i = 0; i < 3; i++) {
            uint8_t nibble = (uint8_t)((data >> (4U * i)) & 0x0FU);
            if ((nibble == 0x0AU) || (nibble == 0x05U)) openNibbles++;
        }
        return openNibbles < 2;
    }

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = (uint16_t)decodeCountBit_;
        result_.serial = 0;   // upstream sets serial/btn to 0 for CAME
        result_.button = 0;
        result_.counter = 0;
        result_.encrypted = false;
        result_.canEmulate = true;
        switch (decodeCountBit_) {
        case AIRFORCE_COUNT_BIT:   result_.type = "Airforce";  break;
        case PRASTEL_25_COUNT_BIT: result_.type = "Prastel 25bit"; break;
        case PRASTEL_42_COUNT_BIT: result_.type = "Prastel 42bit"; break;
        case CAME_24_COUNT_BIT:    result_.type = "CAME 24bit"; break;
        default:                   result_.type = "CAME 12bit"; break;
        }
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPCame)
