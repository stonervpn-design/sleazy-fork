#pragma once
/**
 * @file PPAnsonic.h
 * @brief Ansonic gate remote decoder+encoder.
 *
 * Static PWM: te_short=555us, te_long=1111us, te_delta=120us, 12-bit, OOK/AM.
 * Order LOW-then-HIGH per bit: bit1 = short-LOW + long-HIGH, bit0 = long-LOW + short-HIGH.
 * Ported from Valkyrie ansonic.c.
 */

#include "PPProtocol.h"

class PPAnsonic : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Ansonic";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {555, 1111, 120, 12};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_short * 35) < t.te_delta * 35)) {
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
                    if (decodeCountBit_ >= t.min_count_bit) {
                        return extractData();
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
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else if ((DURATION_DIFF(teLast_, t.te_long) < t.te_delta) &&
                           (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    addBit(0);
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
        pulses.push_back({-(int32_t)(t.te_short * 35)});
        pulses.push_back({(int32_t)t.te_short});

        for (int i = (int)bits - 1; i >= 0; i--) {
            if ((r.data >> i) & 1) {        // bit1 = short LOW + long HIGH
                pulses.push_back({-(int32_t)t.te_short});
                pulses.push_back({(int32_t)t.te_long});
            } else {                        // bit0 = long LOW + short HIGH
                pulses.push_back({-(int32_t)t.te_long});
                pulses.push_back({(int32_t)t.te_short});
            }
        }
        pulses.push_back({-(int32_t)(t.te_short * 35)});
        return pulses;
    }

private:
    enum {
        StepReset = 0,
        StepFoundStartBit,
        StepSaveDuration,
        StepCheckDuration,
    };

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = (uint16_t)decodeCountBit_;
        result_.serial = 0;   // upstream sets serial/btn to 0 for Ansonic
        result_.button = 0;
        result_.counter = 0;
        result_.encrypted = false;
        result_.canEmulate = true;
        result_.type = "Ansonic";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPAnsonic)
