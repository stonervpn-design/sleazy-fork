#pragma once
/**
 * @file PPRoger.h
 * @brief Roger gate remote decoder.
 *
 * 28-bit PWM @433/868 AM. te_short=500us, te_long=1000us, te_delta=270us.
 * Frame framed by a ~te_short*19 (9.5ms) low gap. Within data:
 *   long-high + short-low = bit 1;  short-high + long-low = bit 0.
 * Ported from Valkyrie roger.c. Decode-only: upstream TX is an external encode
 * plugin (enc_roger), not a simple inline encoder.
 */

#include "PPProtocol.h"

class PPRoger : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Roger";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {500, 1000, 270, 28};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& k = getTiming();

        switch (parserStep_) {
        case StepReset:
            if (!level && DURATION_DIFF(duration, k.te_short * 19) < k.te_delta * 5) {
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
                if (DURATION_DIFF(teLast_, k.te_long) < k.te_delta &&
                    DURATION_DIFF(duration, k.te_short) < k.te_delta) {
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else if (DURATION_DIFF(teLast_, k.te_short) < k.te_delta &&
                           DURATION_DIFF(duration, k.te_long) < k.te_delta) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if (DURATION_DIFF(duration, k.te_short * 19) < k.te_delta * 5) {
                    if (DURATION_DIFF(teLast_, k.te_long) < k.te_delta) {
                        addBit(1);
                    }
                    if (DURATION_DIFF(teLast_, k.te_short) < k.te_delta) {
                        addBit(0);
                    }
                    bool found = false;
                    if (decodeCountBit_ == k.min_count_bit) {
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
    enum {
        StepReset = 0,
        StepSaveDuration,
        StepCheckDuration,
    };

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = 28;
        result_.serial = (uint32_t)(decodeData_ & 0x0FFFFFFF); // 28-bit code
        result_.button = 0;
        result_.counter = 0;
        result_.crc = 0;
        result_.crcValid = false;
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.type = "Roger 28bit";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPRoger)
