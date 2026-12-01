#pragma once
/**
 * @file PPDitecGol4.h
 * @brief Ditec GOL4 rolling-code gate remote decoder (decode-only).
 *
 * PWM: te_short=400us, te_long=1100us, te_delta=200us, 54-bit frame.
 * After a long idle gap (~te_long*22) and a te_short*2 start bit, 54 PWM bits
 * are read: bit 1 = short HIGH + long LOW, bit 0 = long HIGH + short LOW; the
 * frame ends on a long trailing gap (~te_long*20). The 54-bit word carries a
 * serial/button/counter block scrambled by a custom LCG + bit-reverse/rotate
 * transform (gol4). Upstream decodes only the raw 54-bit word (no decode-side
 * descramble — the transform is applied only in its encoder), so this is a
 * faithful raw-frame decode. Upstream TX is an external encode_plugin
 * (enc_ditec_gol4); not ported. Ported from Valkyrie ditec_gol4.c.
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPDitecGol4 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Ditec GOL4";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {400, 1100, 200, 54};
        return t;
    }

    void reset() override {
        resetDecoder();
    }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();

        switch (parserStep_) {
        case StepReset:
            if ((!level) &&
                DURATION_DIFF(duration, t.te_long * 22) < (t.te_long * 4)) {
                decodeData_ = 0;
                decodeCountBit_ = 0;
                parserStep_ = StepStartBit;
            }
            break;

        case StepStartBit:
            if (level &&
                DURATION_DIFF(duration, t.te_short * 2) < t.te_delta) {
                parserStep_ = StepSaveDuration;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepSaveDuration:
            if (!level) {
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
                }
            } else {
                if (DURATION_DIFF(teLast_, t.te_long * 20) < (t.te_long * 3)) {
                    bool found = false;
                    if (decodeCountBit_ == t.min_count_bit) {
                        found = extractData();
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    parserStep_ = StepReset;
                    if (found) return true;
                } else {
                    parserStep_ = StepReset;
                }
            }
            break;
        }
        return false;
    }

private:
    enum {
        StepReset = 0,
        StepStartBit,
        StepSaveDuration,
        StepCheckDuration,
    };

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = 54;
        result_.serial = 0;   // gol4-scrambled — not recovered on decode
        result_.button = 0;
        result_.counter = 0;
        result_.encrypted = true;
        result_.canEmulate = false;
        result_.type = PROTOCOL_NAME;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPDitecGol4)
