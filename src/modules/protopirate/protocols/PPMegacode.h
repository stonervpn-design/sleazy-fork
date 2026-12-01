#pragma once
/**
 * @file PPMegacode.h
 * @brief Linear MegaCode 24-bit fixed-code decoder (decode-only).
 *
 * PPM: te_short=te_long=1000us, te_delta=200, 24-bit. Pulse-position coding
 * where the inter-pulse gap (adjusted by the previous bit) selects 0/1.
 * Ported faithfully from Valkyrie subghz megacode.c
 *
 * Decode-only: upstream TX is an external PPM encode plugin (enc_megacode); the
 * gap-adjustment (te_last = dur - te_short*3 after a 0 bit) makes a faithful
 * inverse non-trivial, so no encoder is reconstructed here.
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPMegacode : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "MegaCode";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {1000, 1000, 200, 24};
        return t;
    }

    void reset() override {
        resetDecoder();
        lastBit_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_short * 13) < t.te_delta * 17)) {
                parserStep_ = StepFoundStartBit;
            }
            break;

        case StepFoundStartBit:
            if (level && (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                parserStep_ = StepSaveDuration;
                decodeData_ = 0;
                decodeCountBit_ = 0;
                addBit(1);
                lastBit_ = 1;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepSaveDuration:
            if (!level) {
                if (duration >= (t.te_short * 10)) {
                    parserStep_ = StepReset;
                    if (decodeCountBit_ == t.min_count_bit) {
                        return extractData();
                    }
                    break;
                }
                if (!lastBit_) {
                    teLast_ = duration - t.te_short * 3;
                } else {
                    teLast_ = duration;
                }
                parserStep_ = StepCheckDuration;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepCheckDuration:
            if (level) {
                if ((DURATION_DIFF(teLast_, t.te_short * 5) < t.te_delta * 5) &&
                    (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    addBit(1);
                    lastBit_ = 1;
                    parserStep_ = StepSaveDuration;
                } else if ((DURATION_DIFF(teLast_, t.te_short * 2) < t.te_delta * 2) &&
                           (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    addBit(0);
                    lastBit_ = 0;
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
    uint8_t lastBit_ = 0;
    enum { StepReset = 0, StepFoundStartBit, StepSaveDuration, StepCheckDuration };

    bool extractData() {
        result_.data = decodeData_;
        result_.dataBits = (uint16_t)decodeCountBit_;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = 0;
        result_.button = 0;
        result_.counter = 0;
        result_.crc = 0;
        result_.crcValid = false;
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.type = nullptr;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPMegacode)
