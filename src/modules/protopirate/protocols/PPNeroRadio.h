#pragma once
/**
 * @file PPNeroRadio.h
 * @brief Nero Radio remote decoder (decode-only).
 *
 * PWM: te_short=200us, te_long=400us, te_delta=80us, 56/57-bit.
 * Preamble is a run (>40) of short/short pairs, then a short/(short*4) sync.
 * Data bits: short HIGH + long LOW = 0, long HIGH + short LOW = 1; the final
 * bit is flushed on a long (>=1250us) LOW gap. Upstream TX is an external
 * encode_plugin ("enc_nero_radio") not present here, so TX is not ported —
 * decode-only. Ported faithfully from Valkyrie nero_radio.c.
 */

#include "PPProtocol.h"

class PPNeroRadio : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Nero Radio";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {200, 400, 80, 56};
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
                teLast_ = duration;
                parserStep_ = StepCheckDuration;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepCheckDuration:
            if (!level) {
                if (duration >= ((uint32_t)1250)) {
                    if (DURATION_DIFF(teLast_, t.te_short) < t.te_delta) {
                        addBit(0);
                    } else if (DURATION_DIFF(teLast_, t.te_long) < t.te_delta) {
                        addBit(1);
                    }
                    parserStep_ = StepReset;
                    bool ok = false;
                    if ((decodeCountBit_ == t.min_count_bit) ||
                        (decodeCountBit_ == t.min_count_bit + 1)) {
                        ok = extractData();
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    parserStep_ = StepReset;
                    if (ok) return true;
                    break;
                } else if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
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
        result_.dataBits = (uint16_t)decodeCountBit_;
        result_.serial = (uint32_t)decodeData_;
        result_.button = 0;
        result_.counter = 0;
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.type = PROTOCOL_NAME;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPNeroRadio)
