#pragma once
/**
 * @file PPIntertechnoV3.h
 * @brief Intertechno V3 remote decoder/encoder.
 *
 * PWM/OOK: te_short=275us, te_long=1375us, 32-bit (or 36-bit "dimming").
 * Static code. Ported from Valkyrie intertechno_v3.c (+ enc_intertechno_v3.c).
 */

#include "PPProtocol.h"

class PPIntertechnoV3 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Intertechno_V3";
    static constexpr uint32_t DIMMING_COUNT_BIT = 36;

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {275, 1375, 150, 32};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_short * 37) < t.te_delta * 15)) {
                parserStep_ = StepStartSync;
            }
            break;

        case StepStartSync:
            if (level && (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                parserStep_ = StepFoundSync;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepFoundSync:
            if (!level && (DURATION_DIFF(duration, t.te_short * 10) < t.te_delta * 3)) {
                parserStep_ = StepStartDuration;
                decodeData_ = 0;
                decodeCountBit_ = 0;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepStartDuration:
            if (level && (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                parserStep_ = StepSaveDuration;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepSaveDuration:
            if (!level) {
                if (duration >= (t.te_short * 11)) {
                    parserStep_ = StepStartSync;
                    if ((decodeCountBit_ == t.min_count_bit) ||
                        (decodeCountBit_ == DIMMING_COUNT_BIT)) {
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
                    (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    addBit(0);
                    parserStep_ = StepEndDuration;
                } else if (
                    (DURATION_DIFF(teLast_, t.te_long) < t.te_delta * 2) &&
                    (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    addBit(1);
                    parserStep_ = StepEndDuration;
                } else if (
                    (DURATION_DIFF(teLast_, t.te_short) < t.te_delta * 2) &&
                    (DURATION_DIFF(duration, t.te_short) < t.te_delta) &&
                    (decodeCountBit_ == 27)) {
                    addBit(0);
                    parserStep_ = StepEndDuration;
                } else {
                    parserStep_ = StepReset;
                }
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepEndDuration:
            if (!level && ((DURATION_DIFF(duration, t.te_short) < t.te_delta) ||
                           (DURATION_DIFF(duration, t.te_long) < t.te_delta * 2))) {
                parserStep_ = StepStartDuration;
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
        uint16_t bits = r.dataBits ? r.dataBits : 32;

        // Two-pair sync header
        pulses.push_back({(int32_t)t.te_short});
        pulses.push_back({-(int32_t)(t.te_short * 38)});
        pulses.push_back({(int32_t)t.te_short});
        pulses.push_back({-(int32_t)(t.te_short * 10)});

        for (int i = bits; i > 0; i--) {
            bool dim = (bits == (int)DIMMING_COUNT_BIT) && (i == 9);
            if (dim) {
                pulses.push_back({(int32_t)t.te_short});
                pulses.push_back({-(int32_t)t.te_short});
                pulses.push_back({(int32_t)t.te_short});
                pulses.push_back({-(int32_t)t.te_short});
            } else if ((r.data >> (i - 1)) & 1) {
                pulses.push_back({(int32_t)t.te_short});
                pulses.push_back({-(int32_t)t.te_long});
                pulses.push_back({(int32_t)t.te_short});
                pulses.push_back({-(int32_t)t.te_short});
            } else {
                pulses.push_back({(int32_t)t.te_short});
                pulses.push_back({-(int32_t)t.te_short});
                pulses.push_back({(int32_t)t.te_short});
                pulses.push_back({-(int32_t)t.te_long});
            }
        }
        return pulses;
    }

private:
    enum {
        StepReset = 0,
        StepStartSync,
        StepFoundSync,
        StepStartDuration,
        StepSaveDuration,
        StepCheckDuration,
        StepEndDuration,
    };

    bool extractData() {
        result_.data = decodeData_;
        result_.dataBits = (uint16_t)decodeCountBit_;
        result_.protocolName = PROTOCOL_NAME;
        result_.type = (decodeCountBit_ == DIMMING_COUNT_BIT) ? "Dimming" : nullptr;
        result_.encrypted = false;
        result_.canEmulate = true;
        parserStep_ = StepReset;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPIntertechnoV3)
