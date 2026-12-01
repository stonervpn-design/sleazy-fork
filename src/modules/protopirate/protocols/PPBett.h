#pragma once
/**
 * @file PPBett.h
 * @brief BETT static gate remote decoder.
 *
 * Static OOK, 18-bit. te_short=340us, te_long=2000us, te_delta=150us.
 * Bit value is carried by the HIGH pulse only (long HIGH=1, short HIGH=0);
 * frames are bracketed by a long (~te_short*44) LOW guard. Decode-only:
 * upstream ships an external enc_bett plugin and the inter-bit LOW width is
 * not fixed by the decoder, so a faithful TX cannot be derived here.
 * Ported from Valkyrie bett.c.
 */

#include "PPProtocol.h"

class PPBett : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "BETT";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {340, 2000, 150, 18};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_short * 44) < (t.te_delta * 15))) {
                decodeData_ = 0;
                decodeCountBit_ = 0;
                parserStep_ = StepCheckDuration;
            }
            break;

        case StepSaveDuration:
            if (!level) {
                if (DURATION_DIFF(duration, t.te_short * 44) < (t.te_delta * 15)) {
                    if (decodeCountBit_ == t.min_count_bit) {
                        bool ok = extractData();
                        decodeData_ = 0;
                        decodeCountBit_ = 0;
                        return ok;
                    } else {
                        parserStep_ = StepReset;
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    break;
                } else {
                    if ((DURATION_DIFF(duration, t.te_short) < t.te_delta) ||
                        (DURATION_DIFF(duration, t.te_long) < t.te_delta * 3)) {
                        parserStep_ = StepCheckDuration;
                    } else {
                        parserStep_ = StepReset;
                    }
                }
            }
            break;

        case StepCheckDuration:
            if (level) {
                if (DURATION_DIFF(duration, t.te_long) < t.te_delta * 3) {
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else if (DURATION_DIFF(duration, t.te_short) < t.te_delta) {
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
        StepSaveDuration,
        StepCheckDuration,
    };

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = 18;
        result_.serial = (uint32_t)(decodeData_ & 0x3FFFF);
        result_.button = 0;
        result_.counter = 0;
        result_.crc = 0;
        result_.crcValid = true;   // upstream performs no checksum
        result_.encrypted = false;
        result_.canEmulate = canEmulate();
        result_.type = "BETT 18bit";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPBett)
