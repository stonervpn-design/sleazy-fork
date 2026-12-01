#pragma once
/**
 * @file PPElplast.h
 * @brief Elplast remote decoder.
 *
 * PWM static code, 18-bit. te_short=230us, te_long=1550us, te_delta=160us.
 * Bit1 = long HIGH + short LOW; Bit0 = short HIGH + long LOW.
 * Frame delimited by a (te_long*8) gap. Decode-only upstream (encoder is an
 * external SD plugin).
 * Ported from Valkyrie elplast.c
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPElplast : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Elplast";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {230, 1550, 160, 18};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();

        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_long * 8) < t.te_delta * 13)) {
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
                    (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else if (
                    (DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_long) < t.te_delta)) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if (DURATION_DIFF(duration, t.te_long * 8) < t.te_delta * 13) {
                    if (DURATION_DIFF(teLast_, t.te_long) < t.te_delta) {
                        addBit(1);
                    }
                    if (DURATION_DIFF(teLast_, t.te_short) < t.te_delta) {
                        addBit(0);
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
        result_.dataBits = 18;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = (uint32_t)decodeData_;
        result_.encrypted = false;
        result_.canEmulate = canEmulate();
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPElplast)
