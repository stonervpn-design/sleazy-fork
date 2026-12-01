#pragma once
/**
 * @file PPDooya.h
 * @brief Dooya curtain/blind motor remote decoder/encoder.
 *
 * PWM/OOK: te_short=366us, te_long=733us, 40-bit. Static code.
 * Ported from Valkyrie dooya.c (+ enc_dooya.c).
 */

#include "PPProtocol.h"

class PPDooya : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Dooya";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {366, 733, 120, 40};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_long * 12) < t.te_delta * 20)) {
                parserStep_ = StepFoundStartBit;
            }
            break;

        case StepFoundStartBit:
            if (!level) {
                if (DURATION_DIFF(duration, t.te_long * 2) < t.te_delta * 3) {
                    parserStep_ = StepSaveDuration;
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                } else {
                    parserStep_ = StepReset;
                }
            } else if (DURATION_DIFF(duration, t.te_short * 13) < t.te_delta * 5) {
                break;
            } else {
                parserStep_ = StepReset;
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
                if (duration >= (t.te_long * 4)) {
                    if (DURATION_DIFF(teLast_, t.te_short) < t.te_delta) {
                        addBit(0);
                    } else if (DURATION_DIFF(teLast_, t.te_long) < t.te_delta * 2) {
                        addBit(1);
                    } else {
                        parserStep_ = StepReset;
                        break;
                    }
                    parserStep_ = StepFoundStartBit;
                    if (decodeCountBit_ == t.min_count_bit) {
                        return extractData();
                    }
                    break;
                } else if (
                    (DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_long) < t.te_delta * 2)) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if (
                    (DURATION_DIFF(teLast_, t.te_long) < t.te_delta * 2) &&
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

        if (r.data & 1) {
            pulses.push_back({-(int32_t)(t.te_long * 12 + t.te_long)});
        } else {
            pulses.push_back({-(int32_t)(t.te_long * 12 + t.te_short)});
        }
        pulses.push_back({(int32_t)(t.te_short * 13)});
        pulses.push_back({-(int32_t)(t.te_long * 2)});

        for (int i = bits; i > 0; i--) {
            if ((r.data >> (i - 1)) & 1) {
                pulses.push_back({(int32_t)t.te_long});
                pulses.push_back({-(int32_t)t.te_short});
            } else {
                pulses.push_back({(int32_t)t.te_short});
                pulses.push_back({-(int32_t)t.te_long});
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

PP_REGISTER_PROTOCOL(PPDooya)
