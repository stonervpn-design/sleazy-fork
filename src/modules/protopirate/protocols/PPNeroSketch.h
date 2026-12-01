#pragma once
/**
 * @file PPNeroSketch.h
 * @brief Nero Sketch remote decoder (decode-only).
 *
 * PWM: te_short=330us, te_long=660us, te_delta=150us, 40-bit.
 * Preamble is a run (>40) of short/short pairs then a short/(short*4) sync.
 * Data bits: short HIGH + long LOW = 0, long HIGH + short LOW = 1; the frame
 * ends on a long (>= te_short*2 + te_delta*2) HIGH marker. Upstream TX is an
 * external encode_plugin ("enc_nero_sketch") not present here, so TX is not
 * ported — decode-only. Ported faithfully from Valkyrie nero_sketch.c.
 */

#include "PPProtocol.h"

class PPNeroSketch : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Nero Sketch";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {330, 660, 150, 40};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();

        switch (parserStep_) {
        case StepReset:
            if (level && (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                parserStep_ = StepCheckPreambula;
                teLast_ = duration;
                headerCount_ = 0;
            }
            break;

        case StepCheckPreambula:
            if (level) {
                if ((DURATION_DIFF(duration, t.te_short) < t.te_delta) ||
                    (DURATION_DIFF(duration, t.te_short * 4) < t.te_delta)) {
                    teLast_ = duration;
                } else {
                    parserStep_ = StepReset;
                }
            } else if (DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                if (DURATION_DIFF(teLast_, t.te_short) < t.te_delta) {
                    headerCount_++;
                    break;
                } else if (DURATION_DIFF(teLast_, t.te_short * 4) < t.te_delta) {
                    if (headerCount_ > 40) {
                        parserStep_ = StepSaveDuration;
                        decodeData_ = 0;
                        decodeCountBit_ = 0;
                    } else {
                        parserStep_ = StepReset;
                    }
                } else {
                    parserStep_ = StepReset;
                }
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepSaveDuration:
            if (level) {
                if (duration >= (t.te_short * 2 + t.te_delta * 2)) {
                    parserStep_ = StepReset;
                    bool ok = false;
                    if (decodeCountBit_ == t.min_count_bit) {
                        ok = extractData();
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    if (ok) return true;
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
    enum {
        StepReset = 0,
        StepCheckPreambula,
        StepSaveDuration,
        StepCheckDuration,
    };

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = 40;
        result_.serial = (uint32_t)decodeData_;
        result_.button = 0;
        result_.counter = 0;
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.type = PROTOCOL_NAME;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPNeroSketch)
