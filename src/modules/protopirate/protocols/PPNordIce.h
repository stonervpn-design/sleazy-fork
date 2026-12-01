#pragma once
/**
 * @file PPNordIce.h
 * @brief Nord ICE car alarm key fob decoder.
 *
 * PWM, static code: te_short=300µs, te_long=800µs, 33-bit.
 * Long LOW preamble (~7500µs). short->long = bit 0, long->short = bit 1.
 * Decode-only: upstream TX is an external encode_plugin (not in nord_ice.c),
 * so no encoder is ported here.
 * Ported from Valkyrie nord_ice.c
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPNordIce : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Nord ICE";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {300, 800, 150, 33};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        const uint32_t preamble = t.te_short * 25;   // ~7500µs
        const uint32_t preDelta = t.te_delta * 11;   // ~1650µs

        switch (parserStep_) {
        case StepReset:
            if (!level && DURATION_DIFF(duration, preamble) < preDelta) {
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
                if (DURATION_DIFF(teLast_, t.te_short) < t.te_delta &&
                    DURATION_DIFF(duration, t.te_long) < t.te_delta) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if (DURATION_DIFF(teLast_, t.te_long) < t.te_delta &&
                           DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else if (DURATION_DIFF(duration, preamble) < preDelta) {
                    if (DURATION_DIFF(teLast_, t.te_short) < t.te_delta) {
                        addBit(0);
                    } else if (DURATION_DIFF(teLast_, t.te_long) < t.te_delta) {
                        addBit(1);
                    }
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
            } else {
                parserStep_ = StepReset;
            }
            break;
        }
        return false;
    }

private:
    enum { StepReset = 0, StepSaveDuration, StepCheckDuration };

    bool extractData() {
        result_.data = decodeData_;
        result_.data2 = 0;
        result_.dataBits = 33;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = 0;          // upstream exposes no serial split (static)
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.crcValid = true;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPNordIce)
