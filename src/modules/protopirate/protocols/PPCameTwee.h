#pragma once
/**
 * @file PPCameTwee.h
 * @brief CAME TWEE rolling-DIP remote decoder (decode-only).
 *
 * Manchester-encoded: te_short=500us, te_long=1000us, te_delta=250us, 54-bit.
 * Long header gap (~te_long*51) primes a 3-event Manchester sequence, then bits
 * are recovered via the classic Flipper manchester state machine (inlined here).
 * Upstream CAME TWEE has only an external encode_plugin that rebuilds the frame
 * from the DIP/serial fields (not a simple inverse of decode), so TX is NOT ported
 * this pass — decode-only. Ported from Valkyrie came_twee.c + manchester_decoder.c.
 */

#include "PPProtocol.h"

class PPCameTwee : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "CAME TWEE";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {500, 1000, 250, 54};
        return t;
    }

    void reset() override {
        resetDecoder();
        manchesterState_ = MANCHESTER_RESET_STATE;
    }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        int event = MEvReset;

        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_long * 51) < t.te_delta * 20)) {
                parserStep_ = StepDecoderData;
                decodeData_ = 0;
                decodeCountBit_ = 0;
                manchesterState_ = MANCHESTER_RESET_STATE;
                primeSequence();
            }
            break;

        case StepDecoderData:
            if (!level) {
                if (DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                    event = MEvShortLow;
                } else if (DURATION_DIFF(duration, t.te_long) < t.te_delta) {
                    event = MEvLongLow;
                } else if (duration >= ((uint32_t)t.te_long * 2 + t.te_delta)) {
                    if (decodeCountBit_ == t.min_count_bit) {
                        return extractData();
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    manchesterState_ = MANCHESTER_RESET_STATE;
                    primeSequence();
                    event = MEvReset;
                } else {
                    parserStep_ = StepReset;
                }
            } else {
                if (DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                    event = MEvShortHigh;
                } else if (DURATION_DIFF(duration, t.te_long) < t.te_delta) {
                    event = MEvLongHigh;
                } else {
                    parserStep_ = StepReset;
                }
            }

            if (event != MEvReset) {
                bool data = false;
                bool dataOk = manchesterAdvance(event, data);
                if (dataOk) {
                    decodeData_ = (decodeData_ << 1) | (uint64_t)(!data);
                    decodeCountBit_++;
                }
            }
            break;
        }
        return false;
    }

private:
    // Manchester state machine (ported from toolbox/manchester_decoder.c)
    enum {
        MEvShortLow = 0,
        MEvShortHigh = 2,
        MEvLongLow = 4,
        MEvLongHigh = 6,
        MEvReset = 8,
    };
    enum {
        MStateStart1 = 0,
        MStateMid1 = 1,
        MStateMid0 = 2,
        MStateStart0 = 3,
    };
    static constexpr int MANCHESTER_RESET_STATE = MStateMid1;

    int manchesterState_ = MANCHESTER_RESET_STATE;

    enum {
        StepReset = 0,
        StepDecoderData,
    };

    // Returns true when a data bit is produced; writes it to `data`.
    bool manchesterAdvance(int event, bool& data) {
        static const uint8_t transitions[] = {0b00000001, 0b10010001, 0b10011011, 0b11111011};
        bool result = false;
        int newState;
        if (event == MEvReset) {
            newState = MANCHESTER_RESET_STATE;
        } else {
            newState = (transitions[manchesterState_] >> event) & 0x3;
            if (newState == manchesterState_) {
                newState = MANCHESTER_RESET_STATE;
            } else if (newState == MStateMid0) {
                data = false;
                result = true;
            } else if (newState == MStateMid1) {
                data = true;
                result = true;
            }
        }
        manchesterState_ = newState;
        return result;
    }

    // Upstream primes the decoder with LongLow, LongHigh, ShortLow after the header.
    void primeSequence() {
        bool tmp = false;
        manchesterAdvance(MEvLongLow, tmp);
        manchesterAdvance(MEvLongHigh, tmp);
        manchesterAdvance(MEvShortLow, tmp);
    }

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = 54;
        // Upstream splits serial/DIP in the get_string plugin (dropped); raw code only.
        result_.serial = (uint32_t)(decodeData_ & 0xFFFFFFFF);
        result_.button = 0;
        result_.counter = 0;
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.type = "CAME TWEE";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPCameTwee)
