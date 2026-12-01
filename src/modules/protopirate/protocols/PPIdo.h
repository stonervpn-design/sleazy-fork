#pragma once
/**
 * @file PPIdo.h
 * @brief iDo 117/111 remote decoder (decode-only).
 *
 * PWM-style: te_short=450us, te_long=1450us, te_delta=150us, >=48-bit.
 * Preamble is a long (~te_short*10) HIGH followed by a matching LOW; data bits
 * are short/long pulse pairs. Upstream iDo has a NULL encoder (no TX), so this
 * is decode-only. Ported faithfully from Valkyrie ido.c.
 */

#include "PPProtocol.h"

class PPIdo : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "iDo 117/111";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {450, 1450, 150, 48};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();

        switch (parserStep_) {
        case StepReset:
            if (level && (DURATION_DIFF(duration, t.te_short * 10) < t.te_delta * 5)) {
                parserStep_ = StepFoundPreambula;
            }
            break;

        case StepFoundPreambula:
            if (!level && (DURATION_DIFF(duration, t.te_short * 10) < t.te_delta * 5)) {
                parserStep_ = StepSaveDuration;
                decodeData_ = 0;
                decodeCountBit_ = 0;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepSaveDuration:
            if (level) {
                if (duration >= ((uint32_t)t.te_short * 5 + t.te_delta)) {
                    parserStep_ = StepFoundPreambula;
                    if (decodeCountBit_ >= t.min_count_bit) {
                        return extractData();
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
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
            if (!level) {
                if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_long) < t.te_delta * 3)) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta * 3) &&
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
    enum {
        StepReset = 0,
        StepFoundPreambula,
        StepSaveDuration,
        StepCheckDuration,
    };

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = (uint16_t)decodeCountBit_;
        result_.serial = (uint32_t)decodeData_;
        result_.button = 0;
        result_.counter = 0;
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.type = PROTOCOL_NAME;

        decodeData_ = 0;
        decodeCountBit_ = 0;
        parserStep_ = StepFoundPreambula;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPIdo)
