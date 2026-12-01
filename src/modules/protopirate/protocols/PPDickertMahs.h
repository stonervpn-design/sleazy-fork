#pragma once
/**
 * @file PPDickertMahs.h
 * @brief Dickert MAHS fixed-code gate remote decoder (decode-only).
 *
 * te_short=400us, te_long=800us, te_delta=100us, min 36 bits. Static (non-
 * rolling) protocol. After a very long idle gap (~te_long*50) and a te_short
 * lead-in, bits arrive as low/high duration pairs whose durations sum to ~1200us;
 * the leading LOW duration selects the bit (long=1, short=0). A frame is emitted
 * on the next long idle gap once >= 36 bits were collected. No serial/button
 * split and no encryption (serial/btn forced to 0 upstream).
 * Upstream TX is an external encode_plugin (enc_dickert_mahs); not ported here.
 * Ported from Valkyrie dickert_mahs.c.
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPDickertMahs : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Dickert MAHS";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {400, 800, 100, 36};
        return t;
    }

    void reset() override {
        resetDecoder();
        tmpCnt_ = 0;
        tmp_[0] = 0;
        tmp_[1] = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();

        switch (parserStep_) {
        case StepReset: {
            bool found = false;
            if (decodeCountBit_ >= t.min_count_bit) {
                found = extractData();
                decodeData_ = 0;
                decodeCountBit_ = 0;
            }
            if ((!level) &&
                DURATION_DIFF(duration, t.te_long * 50) < t.te_delta * 70) {
                parserStep_ = StepInitial;
            }
            if (found) return true;
            break;
        }

        case StepInitial:
            if (!level) {
                break;
            } else if (DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                parserStep_ = StepRecording;
                decodeData_ = 0;
                decodeCountBit_ = 0;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepRecording:
            if ((!level && tmpCnt_ == 0) || (level && tmpCnt_ == 1)) {
                tmp_[tmpCnt_] = duration;
                tmpCnt_++;

                if (tmpCnt_ == 2) {
                    if (DURATION_DIFF(tmp_[0] + tmp_[1], 1200) < t.te_delta) {
                        if (DURATION_DIFF(tmp_[0], t.te_long) < t.te_delta) {
                            addBit(1);
                        } else if (DURATION_DIFF(tmp_[0], t.te_short) < t.te_delta) {
                            addBit(0);
                        }
                        tmpCnt_ = 0;
                    } else {
                        tmpCnt_ = 0;
                        parserStep_ = StepReset;
                    }
                }
            } else {
                tmpCnt_ = 0;
                parserStep_ = StepReset;
            }
            break;
        }
        return false;
    }

private:
    uint32_t tmp_[2] = {0, 0};
    uint8_t tmpCnt_ = 0;

    enum {
        StepReset = 0,
        StepInitial,
        StepRecording,
    };

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = (uint16_t)decodeCountBit_;
        result_.serial = 0;
        result_.button = 0;
        result_.counter = 0;
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.type = PROTOCOL_NAME;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPDickertMahs)
