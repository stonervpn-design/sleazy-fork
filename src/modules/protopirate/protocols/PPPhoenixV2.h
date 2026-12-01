#pragma once
/**
 * @file PPPhoenixV2.h
 * @brief Phoenix V2 rolling-code remote decoder.
 *
 * PWM/PPM, 52-bit. te_short=427us, te_long=853us, te_delta=100us.
 * Preamble = (te_short*60) gap; each data group begins with a (te_short*6)
 * start burst, bits are short/long PWM, and a (te_short*10) gap ends a group.
 * Bit1 = short HIGH + long LOW; Bit0 = long HIGH + short LOW.
 * The counter field is encrypted (feedback XOR cipher). Decode stores the raw
 * 52-bit frame only (upstream .c does not split serial/btn/cnt here; that lives
 * in the external display plugin). Decode-only (dynamic encoder is an external
 * SD plugin that advances the rolling counter).
 * Ported from Valkyrie phoenix_v2.c
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPPhoenixV2 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Phoenix_V2";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {427, 853, 100, 52};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();

        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_short * 60) < t.te_delta * 30)) {
                parserStep_ = StepFoundStartBit;
            }
            break;

        case StepFoundStartBit:
            if (level && (DURATION_DIFF(duration, t.te_short * 6) < t.te_delta * 4)) {
                parserStep_ = StepSaveDuration;
                decodeData_ = 0;
                decodeCountBit_ = 0;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepSaveDuration:
            if (!level) {
                if (duration >= (t.te_short * 10 + t.te_delta)) {
                    parserStep_ = StepFoundStartBit;
                    if (decodeCountBit_ == t.min_count_bit) {
                        bool ok = extractData();
                        decodeData_ = 0;
                        decodeCountBit_ = 0;
                        if (ok) return true;
                        break;
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    break;
                } else {
                    teLast_ = duration;
                    parserStep_ = StepCheckDuration;
                }
            }
            break;

        case StepCheckDuration:
            if (level) {
                if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_long) < t.te_delta * 3)) {
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else if (
                    (DURATION_DIFF(teLast_, t.te_long) < t.te_delta * 3) &&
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
        }
        return false;
    }

private:
    enum {
        StepReset = 0,
        StepFoundStartBit,
        StepSaveDuration,
        StepCheckDuration,
    };

    bool extractData() {
        result_.data = decodeData_;
        result_.dataBits = 52;
        result_.protocolName = PROTOCOL_NAME;
        // Raw-frame layout before transmit bit-reversal is [cnt:12][btn:8][serial:32].
        // The received frame is bit-reversed; expose the low 32 bits as a best-effort
        // serial so history has something stable, but the counter stays encrypted.
        result_.serial = (uint32_t)decodeData_;
        result_.encrypted = true;
        result_.canEmulate = canEmulate();
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPPhoenixV2)
