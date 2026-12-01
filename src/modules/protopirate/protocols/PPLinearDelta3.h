#pragma once
/**
 * @file PPLinearDelta3.h
 * @brief Linear Delta 3 8-bit DIP fixed-code decoder/encoder.
 *
 * PWM: te_short=500us, te_long=2000us, te_delta=150, 8-bit.
 * Inverted bit mapping (short=1, long=0). Requires two identical frames to
 * confirm. Ported faithfully from Valkyrie subghz linear_delta3.c
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPLinearDelta3 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "LinearDelta3";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {500, 2000, 150, 8};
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
            if ((!level) && (DURATION_DIFF(duration, t.te_short * 70) < t.te_delta * 24)) {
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
                if (duration >= (t.te_short * 10)) {
                    parserStep_ = StepReset;
                    if (DURATION_DIFF(teLast_, t.te_short) < t.te_delta) {
                        addBit(1);
                    } else if (DURATION_DIFF(teLast_, t.te_long) < t.te_delta) {
                        addBit(0);
                    }
                    if (decodeCountBit_ == t.min_count_bit) {
                        bool match = (lastData_ == decodeData_) && lastData_;
                        parserStep_ = StepSaveDuration;
                        lastData_ = decodeData_;
                        if (match) {
                            return extractData();
                        }
                    }
                    break;
                }

                if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_short * 7) < t.te_delta)) {
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else if ((DURATION_DIFF(teLast_, t.te_long) < t.te_delta) &&
                           (DURATION_DIFF(duration, t.te_long) < t.te_delta)) {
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

    // TX reconstructed as the inverse of the decode FSM. Real remotes repeat the
    // frame; the decoder needs two identical frames to confirm.
    std::vector<PPPulse> generatePulseData(const PPDecodeResult& r) override {
        std::vector<PPPulse> pulses;
        auto& t = getTiming();
        pulses.push_back({-(int32_t)(t.te_short * 70)});  // guard
        for (int i = 7; i >= 0; i--) {
            bool bit = (r.data >> i) & 1;                 // 1=short, 0=long
            pulses.push_back({(int32_t)(bit ? t.te_short : t.te_long)});  // HIGH
            if (i == 0) {
                pulses.push_back({-(int32_t)(t.te_short * 10)});          // terminating gap
            } else {
                pulses.push_back({-(int32_t)(bit ? t.te_short * 7 : t.te_long)});  // LOW
            }
        }
        return pulses;
    }

private:
    uint32_t lastData_ = 0;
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

PP_REGISTER_PROTOCOL(PPLinearDelta3)
