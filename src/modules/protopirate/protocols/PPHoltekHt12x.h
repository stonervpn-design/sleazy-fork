#pragma once
/**
 * @file PPHoltekHt12x.h
 * @brief Holtek HT12x 12-bit static code decoder+encoder.
 *
 * Static PWM: te_short=320us, te_long=640us, te_delta=200us, 12-bit.
 * Order LOW-then-HIGH per bit: bit0 = short-LOW + long-HIGH, bit1 = long-LOW + short-HIGH.
 * Requires two identical consecutive frames before reporting (upstream last_data check).
 * Ported from Valkyrie holtek_ht12x.c (TE serialize logic dropped — decode-irrelevant).
 */

#include "PPProtocol.h"

class PPHoltekHt12x : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Holtek_HT12X";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {320, 640, 200, 12};
        return t;
    }

    void reset() override {
        resetDecoder();
        lastData_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_short * 28) < t.te_delta * 20)) {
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
                        if ((lastData_ == decodeData_) && lastData_) {
                            found = true;
                        }
                        lastData_ = decodeData_;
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
                if ((DURATION_DIFF(teLast_, t.te_long) < t.te_delta * 2) &&
                    (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                           (DURATION_DIFF(duration, t.te_long) < t.te_delta * 2)) {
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
        pulses.push_back({-(int32_t)(t.te_short * 28)});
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
    uint64_t lastData_ = 0;

    enum {
        StepReset = 0,
        StepFoundStartBit,
        StepSaveDuration,
        StepCheckDuration,
    };

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = 12;
        result_.serial = (uint32_t)(decodeData_ & 0xFFF);
        result_.button = 0;
        result_.counter = 0;
        result_.encrypted = false;
        result_.canEmulate = true;
        result_.type = "Holtek HT12X";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPHoltekHt12x)
