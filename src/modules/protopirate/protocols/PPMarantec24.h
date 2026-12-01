#pragma once
/**
 * @file PPMarantec24.h
 * @brief Marantec 24-bit remote decoder.
 *
 * PWM static code, 24-bit. te_short=800us, te_long=1600us, te_delta=200us.
 * Bit0 = long HIGH + (te_short*3) LOW; Bit1 = short HIGH + (te_long*2) LOW.
 * Frame delimited by a (te_long*9) gap. 868 MHz AM. Decode-only upstream
 * (encoder is an external SD plugin).
 * Ported from Valkyrie marantec24.c
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPMarantec24 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Marantec24";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {800, 1600, 200, 24};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();

        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_long * 9) < t.te_delta * 4)) {
                decodeData_ = 0;
                decodeCountBit_ = 0;
                parserStep_ = StepSaveDuration;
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
                if ((DURATION_DIFF(teLast_, t.te_long) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_short * 3) < t.te_delta)) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if (
                    (DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_long * 2) < t.te_delta)) {
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else if (DURATION_DIFF(duration, t.te_long * 9) < t.te_delta * 4) {
                    if (DURATION_DIFF(teLast_, t.te_long) < t.te_delta) {
                        addBit(0);
                    }
                    if (DURATION_DIFF(teLast_, t.te_short) < t.te_delta) {
                        addBit(1);
                    }
                    if (decodeCountBit_ == t.min_count_bit) {
                        bool ok = extractData();
                        decodeData_ = 0;
                        decodeCountBit_ = 0;
                        parserStep_ = StepReset;
                        if (ok) return true;
                        break;
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    parserStep_ = StepReset;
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
        StepSaveDuration,
        StepCheckDuration,
    };

    bool extractData() {
        result_.data = decodeData_;
        result_.dataBits = 24;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = (uint32_t)decodeData_;
        result_.encrypted = false;
        result_.canEmulate = canEmulate();
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPMarantec24)
