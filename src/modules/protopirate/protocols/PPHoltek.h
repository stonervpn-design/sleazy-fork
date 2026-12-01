#pragma once
/**
 * @file PPHoltek.h
 * @brief Holtek HT6xxx 40-bit static code decoder+encoder.
 *
 * Static PWM: te_short=430us, te_long=870us, te_delta=100us, 40-bit.
 * Order LOW-then-HIGH per bit: bit0 = short-LOW + long-HIGH, bit1 = long-LOW + short-HIGH.
 * Frame must carry the Holtek header nibble: (data & 0xF000000000) == 0x5000000000.
 * Ported from Valkyrie holtek.c.
 */

#include "PPProtocol.h"

class PPHoltek : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Holtek";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {430, 870, 100, 40};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_short * 36) < t.te_delta * 36)) {
                parserStep_ = StepFoundStartBit;
            }
            break;

        case StepFoundStartBit:
            if ((level) && (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                parserStep_ = StepSaveDuration;
                decodeData_ = 0;
                decodeCountBit_ = 0;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepSaveDuration:
            if (!level) {
                if (duration >= ((uint32_t)t.te_short * 10 + t.te_delta)) {
                    bool found = false;
                    if (decodeCountBit_ == t.min_count_bit) {
                        if ((decodeData_ & HOLTEK_HEADER_MASK) == HOLTEK_HEADER) {
                            found = true;
                        }
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    parserStep_ = StepFoundStartBit;
                    if (found) return extractData();
                    break;
                } else {
                    teLast_ = duration;
                    parserStep_ = StepCheckDuration;
                }
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepCheckDuration:
            if (level) {
                if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_long) < t.te_delta * 2)) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if ((DURATION_DIFF(teLast_, t.te_long) < t.te_delta * 2) &&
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
        uint16_t bits = r.dataBits ? r.dataBits : 40;

        // Header gap + start bit
        pulses.push_back({-(int32_t)(t.te_short * 36)});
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
        pulses.push_back({-(int32_t)((uint32_t)t.te_short * 10 + t.te_delta)});
        return pulses;
    }

private:
    static constexpr uint64_t HOLTEK_HEADER_MASK = 0xF000000000ULL;
    static constexpr uint64_t HOLTEK_HEADER      = 0x5000000000ULL;

    enum {
        StepReset = 0,
        StepFoundStartBit,
        StepSaveDuration,
        StepCheckDuration,
    };

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = 40;
        // Upstream holtek.c does no serial/button split; expose the raw code.
        result_.serial = (uint32_t)(decodeData_ & 0xFFFFFFFF);
        result_.button = 0;
        result_.counter = 0;
        result_.encrypted = false;
        result_.canEmulate = true;
        result_.type = "Holtek 40bit";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPHoltek)
