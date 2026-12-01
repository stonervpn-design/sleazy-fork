#pragma once
/**
 * @file PPDoitrand.h
 * @brief Doitrand remote decoder/encoder.
 *
 * PWM/OOK: te_short=400us, te_long=1100us, 37-bit. Static code.
 * Ported from Valkyrie doitrand.c (+ enc_doitrand.c).
 */

#include "PPProtocol.h"

class PPDoitrand : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Doitrand";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {400, 1100, 150, 37};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_short * 62) < t.te_delta * 30)) {
                parserStep_ = StepFoundStartBit;
            }
            break;

        case StepFoundStartBit:
            if (level && (DURATION_DIFF(duration, t.te_short * 2) < t.te_delta * 3)) {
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
                    parserStep_ = StepFoundStartBit;
                    bool found = (decodeCountBit_ == t.min_count_bit);
                    if (found) {
                        bool r = extractData();
                        decodeData_ = 0;
                        decodeCountBit_ = 0;
                        return r;
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    break;
                } else {
                    teLast_ = duration;
                    parserStep_ = StepCheckDuration;
                }
            }
            break;

        case StepCheckDuration:
            if (level) {
                if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_long) < t.te_delta * 3)) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if (
                    (DURATION_DIFF(teLast_, t.te_long) < t.te_delta * 3) &&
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
        uint16_t bits = r.dataBits ? r.dataBits : 37;

        pulses.push_back({-(int32_t)(t.te_short * 62)});
        pulses.push_back({(int32_t)(t.te_short * 2 - 100)});

        for (int i = bits; i > 0; i--) {
            if ((r.data >> (i - 1)) & 1) {
                pulses.push_back({-(int32_t)t.te_long});
                pulses.push_back({(int32_t)t.te_short});
            } else {
                pulses.push_back({-(int32_t)t.te_short});
                pulses.push_back({(int32_t)t.te_long});
            }
        }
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
        result_.data = decodeData_;
        result_.dataBits = (uint16_t)decodeCountBit_;
        result_.protocolName = PROTOCOL_NAME;
        result_.encrypted = false;
        result_.canEmulate = true;
        parserStep_ = StepReset;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPDoitrand)
