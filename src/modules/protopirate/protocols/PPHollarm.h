#pragma once
/**
 * @file PPHollarm.h
 * @brief Hollarm alarm remote decoder.
 *
 * PPM/PWM static code, 42-bit. te_short=200us, te_long=1000us, te_delta=200us.
 * Bit0 = short HIGH + long LOW; Bit1 = short HIGH + (te_short*8) LOW.
 * Frame delimited by a (te_short*12) gap. Last byte is a checksum: the sum of
 * the four preceding payload bytes (mod 256). Decode-only upstream (encoder is
 * an external SD plugin, not present in the tree).
 * Ported from Valkyrie hollarm.c
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPHollarm : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Hollarm";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {200, 1000, 200, 42};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();

        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_short * 12) < t.te_delta * 2)) {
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
                if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_long) < t.te_delta)) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if (
                    (DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_short * 8) < t.te_delta)) {
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else if (DURATION_DIFF(duration, t.te_short * 12) < t.te_delta) {
                    addBit(0);
                    if (decodeCountBit_ == t.min_count_bit) {
                        if (extractData()) {
                            decodeData_ = 0;
                            decodeCountBit_ = 0;
                            parserStep_ = StepReset;
                            return true;
                        }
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
        uint64_t data = decodeData_ >> 2;

        uint8_t bytesum = ((data >> 32) & 0xFF) + ((data >> 24) & 0xFF) +
                          ((data >> 16) & 0xFF) + ((data >> 8) & 0xFF);
        if (bytesum != (uint8_t)(data & 0xFF)) {
            return false;
        }

        result_.data = data;
        result_.dataBits = 42;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = (uint32_t)(data >> 8);
        result_.crc = (uint8_t)(data & 0xFF);
        result_.crcValid = true;
        result_.encrypted = false;
        result_.canEmulate = canEmulate();
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPHollarm)
