#pragma once
/**
 * @file PPFaacTm.h
 * @brief FAAC TM 12-bit static (DIP) code decoder (decode-only).
 *
 * te_short=400us, te_long=800us, te_delta=120us, 12-bit static.
 * Frame = a ~35*Te LOW header gap, a Te HIGH start bit, then 12 bits each sent
 * as a LOW+HIGH pair: bit 1 = Te LOW + 2Te HIGH, bit 0 = 2Te LOW + Te HIGH; a
 * LOW >= 4*Te ends the frame. The 12-bit word is the DIP-switch address. Te is
 * measured per frame from the accumulated edge durations.
 *
 * Non-encrypted static code. Upstream TX is an external .fal encoder
 * (enc_faac_tm) whose source is not in this tree, so TX is NOT ported (would be
 * inventing an encoder) — canEmulate()=false. Ported from Valkyrie faac_tm.c.
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPFaacTm : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "FAAC TM";

    static constexpr uint32_t HEADER_TE = 35;

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {400, 800, 120, 12};
        return t;
    }

    void reset() override {
        resetDecoder();
        te_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();

        switch (parserStep_) {
        case StepReset:
            if (!level &&
                DURATION_DIFF(duration, t.te_short * HEADER_TE) < t.te_delta * HEADER_TE) {
                parserStep_ = StepFoundStartBit;
            }
            break;

        case StepFoundStartBit:
            if (!level) {
                break;
            } else if (DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                parserStep_ = StepSaveDuration;
                decodeData_ = 0;
                decodeCountBit_ = 0;
                te_ = duration;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepSaveDuration:
            if (!level) {
                if (duration >= (t.te_short * 4)) {
                    parserStep_ = StepFoundStartBit;
                    bool found = false;
                    if (decodeCountBit_ == t.min_count_bit) {
                        te_ /= (decodeCountBit_ * 3 + 1);
                        found = extractData();
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    if (found) return true;
                    break;
                }
                teLast_ = duration;
                te_ += duration;
                parserStep_ = StepCheckDuration;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepCheckDuration:
            if (level) {
                te_ += duration;
                if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_long) < t.te_delta)) {
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else if ((DURATION_DIFF(teLast_, t.te_long) < t.te_delta) &&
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
    uint32_t te_ = 0;

    enum {
        StepReset = 0,
        StepFoundStartBit,
        StepSaveDuration,
        StepCheckDuration,
    };

    bool extractData() {
        uint32_t data = (uint32_t)(decodeData_ & 0xFFF);
        result_.protocolName = PROTOCOL_NAME;
        result_.data = data;
        result_.dataBits = 12;
        result_.serial = data;  // 12-bit DIP address
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.type = PROTOCOL_NAME;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPFaacTm)
