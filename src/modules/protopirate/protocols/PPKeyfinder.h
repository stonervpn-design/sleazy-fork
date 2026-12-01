#pragma once
/**
 * @file PPKeyfinder.h
 * @brief KeyFinder remote decoder (decode-only).
 *
 * PWM: te_short=400us, te_long=1200us, te_delta=150us, 24-bit.
 * Starts on a long (~te_short*10) LOW gap; bit1 = short HIGH + long LOW,
 * bit0 = long HIGH + short LOW. After the 24 data bits the frame is
 * terminated by four short HIGH markers. Upstream TX is an external
 * encode_plugin ("enc_keyfinder") whose source is not present, so TX is not
 * ported — decode-only. Ported faithfully from Valkyrie keyfinder.c.
 */

#include "PPProtocol.h"

class PPKeyfinder : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "KeyFinder";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {400, 1200, 150, 24};
        return t;
    }

    void reset() override {
        resetDecoder();
        endCount_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();

        switch (parserStep_) {
        case StepReset:
            if (!level && (DURATION_DIFF(duration, t.te_short * 10) < t.te_delta * 5)) {
                decodeData_ = 0;
                decodeCountBit_ = 0;
                parserStep_ = StepSaveDuration;
            }
            break;

        case StepSaveDuration:
            if (decodeCountBit_ == t.min_count_bit) {
                if (level && (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    endCount_++;
                    if (endCount_ == 4) {
                        parserStep_ = StepFinish;
                        endCount_ = 0;
                    }
                } else if (!level && (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    break;
                } else {
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    endCount_ = 0;
                    parserStep_ = StepReset;
                }
                break;
            }

            if (level) {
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

        case StepFinish:
            if (decodeCountBit_ == t.min_count_bit) {
                bool ok = extractData();
                decodeData_ = 0;
                decodeCountBit_ = 0;
                endCount_ = 0;
                parserStep_ = StepReset;
                return ok;
            }
            decodeData_ = 0;
            decodeCountBit_ = 0;
            endCount_ = 0;
            parserStep_ = StepReset;
            break;
        }
        return false;
    }

private:
    uint8_t endCount_ = 0;

    enum {
        StepReset = 0,
        StepSaveDuration,
        StepCheckDuration,
        StepFinish,
    };

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = 24;
        result_.serial = (uint32_t)(decodeData_ & 0xFFFFFF);
        result_.button = 0;
        result_.counter = 0;
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.type = PROTOCOL_NAME;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPKeyfinder)
