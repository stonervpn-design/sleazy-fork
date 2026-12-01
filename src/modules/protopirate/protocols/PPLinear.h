#pragma once
/**
 * @file PPLinear.h
 * @brief Linear (Multicode) 10-bit DIP fixed-code decoder/encoder.
 *
 * PWM: te_short=500us, te_long=1500us, te_delta=350, 10-bit.
 * bit = HIGH then LOW; final bit captured on the inter-frame gap.
 * Ported faithfully from Valkyrie subghz linear.c
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPLinear : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Linear";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {500, 1500, 350, 10};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_short * 42) < t.te_delta * 15)) {
                decodeData_ = 0;
                decodeCountBit_ = 0;
                parserStep_ = StepSaveDuration;
            }
            break;

        case StepSaveDuration:
            if (level) {
                teLast_ = duration;
                parserStep_ = StepCheckDuration;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepCheckDuration:
            if (!level) {
                if (duration >= (t.te_short * 5)) {
                    parserStep_ = StepReset;
                    if (DURATION_DIFF(duration, t.te_short * 42) > t.te_delta * 15) {
                        break;
                    }
                    if (DURATION_DIFF(teLast_, t.te_short) < t.te_delta) {
                        addBit(0);
                    } else if (DURATION_DIFF(teLast_, t.te_long) < t.te_delta) {
                        addBit(1);
                    }
                    if (decodeCountBit_ == t.min_count_bit) {
                        return extractData();
                    }
                    break;
                }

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

    // TX reconstructed as the inverse of the decode FSM (bit = HIGH then LOW).
    std::vector<PPPulse> generatePulseData(const PPDecodeResult& r) override {
        std::vector<PPPulse> pulses;
        auto& t = getTiming();
        pulses.push_back({-(int32_t)(t.te_short * 42)});  // guard
        for (int i = 9; i >= 0; i--) {
            bool bit = (r.data >> i) & 1;
            pulses.push_back({(int32_t)(bit ? t.te_long : t.te_short)});  // HIGH
            if (i == 0) {
                pulses.push_back({-(int32_t)(t.te_short * 42)});          // terminating gap
            } else {
                pulses.push_back({-(int32_t)(bit ? t.te_short : t.te_long)});  // LOW
            }
        }
        return pulses;
    }

private:
    enum { StepReset = 0, StepSaveDuration, StepCheckDuration };

    bool extractData() {
        result_.data = decodeData_;
        result_.dataBits = (uint16_t)decodeCountBit_;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = 0;
        result_.button = 0;
        result_.counter = 0;
        result_.crc = 0;
        result_.crcValid = false;
        result_.encrypted = false;
        result_.canEmulate = true;
        result_.type = nullptr;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPLinear)
