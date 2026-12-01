#pragma once
/**
 * @file PPHormann.h
 * @brief Hormann HSM fixed-code remote decoder (decode-only).
 *
 * PWM/static: te_short=500us, te_long=1000us, te_delta=200us, 44-bit.
 * Header = ~te_short*24 HIGH, then a te_short start gap, then per-bit PWM:
 *   bit 0 = short HIGH + long LOW,  bit 1 = long HIGH + short LOW.
 * A frame is emitted on the inter-frame sync (HIGH >= te_short*5) once >=44 bits
 * are decoded AND the fixed bit-pattern 0xFF000000003 is present in the data.
 * Upstream TX is an external encode_plugin (enc_hormann); its exact framing
 * (header length, repeats, trailing sync) is not present in this .c, so TX is
 * NOT ported this pass to avoid fabricating timing — decode-only. Ported from
 * Valkyrie hormann.c.
 */

#include "PPProtocol.h"

class PPHormann : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Hormann HSM";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {500, 1000, 200, 44};
        return t;
    }

    void reset() override {
        resetDecoder();
    }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();

        switch (parserStep_) {
        case StepReset:
            if (level && (DURATION_DIFF(duration, t.te_short * 24) < t.te_delta * 24)) {
                parserStep_ = StepFoundStartBit;
            }
            break;

        case StepFoundStartBit:
            if ((!level) && (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                parserStep_ = StepSaveDuration;
                decodeData_ = 0;
                decodeCountBit_ = 0;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepSaveDuration:
            if (level) {
                if (duration >= (t.te_short * 5) && checkPattern()) {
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
            if (!level) {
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

private:
    static constexpr uint64_t HSM_PATTERN = 0xFF000000003ULL;

    enum {
        StepReset = 0,
        StepFoundStartBit,
        StepSaveDuration,
        StepCheckDuration,
    };

    bool checkPattern() const {
        return (decodeData_ & HSM_PATTERN) == HSM_PATTERN;
    }

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = (uint16_t)decodeCountBit_;
        // Static fixed code: upstream does not split serial/button in the decoder.
        result_.serial = (uint32_t)(decodeData_ & 0xFFFFFFFF);
        result_.button = 0;
        result_.counter = 0;
        result_.crcValid = true;
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.type = PROTOCOL_NAME;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPHormann)
