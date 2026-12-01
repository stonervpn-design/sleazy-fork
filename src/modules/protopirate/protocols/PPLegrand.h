#pragma once
/**
 * @file PPLegrand.h
 * @brief Legrand remote decoder.
 *
 * PWM static code, 18-bit. te_short=375us, te_long=1125us, te_delta=150us.
 * Bit0 = long->short transition; Bit1 = short->long transition (per-edge).
 * Frame preceded by a (te_short*16) gap; requires two identical frames before
 * emitting. Decode-only upstream (encoder is an external SD plugin).
 * Ported from Valkyrie legrand.c
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPLegrand : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Legrand";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {375, 1125, 150, 18};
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
            if (!level && DURATION_DIFF(duration, t.te_short * 16) < t.te_delta * 8) {
                parserStep_ = StepFirstBit;
                decodeData_ = 0;
                decodeCountBit_ = 0;
            }
            break;

        case StepFirstBit:
            if (level) {
                if (DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                    addBit(0);
                }
                if (DURATION_DIFF(duration, t.te_long) < t.te_delta * 3) {
                    addBit(1);
                }
                if (decodeCountBit_ > 0) {
                    parserStep_ = StepSaveDuration;
                    break;
                }
            }
            parserStep_ = StepReset;
            break;

        case StepSaveDuration:
            if (!level) {
                teLast_ = duration;
                parserStep_ = StepCheckDuration;
                break;
            }
            parserStep_ = StepReset;
            break;

        case StepCheckDuration:
            if (level) {
                uint8_t found = 0;

                if (DURATION_DIFF(teLast_, t.te_long) < t.te_delta * 3 &&
                    DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                    found = 1;
                    addBit(0);
                }
                if (DURATION_DIFF(teLast_, t.te_short) < t.te_delta &&
                    DURATION_DIFF(duration, t.te_long) < t.te_delta * 3) {
                    found = 1;
                    addBit(1);
                }

                if (found) {
                    if (decodeCountBit_ < t.min_count_bit) {
                        parserStep_ = StepSaveDuration;
                        break;
                    }
                    if (lastData_ && (lastData_ == decodeData_)) {
                        parserStep_ = StepReset;
                        return extractData();
                    }
                    lastData_ = decodeData_;
                }
            }
            parserStep_ = StepReset;
            break;
        }
        return false;
    }

private:
    uint64_t lastData_ = 0;

    enum {
        StepReset = 0,
        StepFirstBit,
        StepSaveDuration,
        StepCheckDuration,
    };

    bool extractData() {
        result_.data = decodeData_;
        result_.dataBits = (uint16_t)decodeCountBit_;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = (uint32_t)decodeData_;
        result_.encrypted = false;
        result_.canEmulate = canEmulate();
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPLegrand)
