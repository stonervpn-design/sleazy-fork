#pragma once
/**
 * @file PPPrastel.h
 * @brief Prastel remote decoder (decode-only).
 *
 * PWM/OOK: te_short=320us, te_long=640us, 42-bit. Scrambled serial/btn/cnt.
 * Upstream has NO encoder (encoder vtable is NULL) -> decode-only.
 * Ported from Valkyrie prastel.c.
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPPrastel : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Prastel";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }  // upstream encoder is NULL

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {320, 640, 150, 42};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        switch (parserStep_) {
        case StepReset:
            if ((!level) && (duration > t.te_short * 12) && (duration < t.te_short * 86)) {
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
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepSaveDuration:
            if (!level) {
                if (duration >= (t.te_short * 4)) {
                    parserStep_ = StepFoundStartBit;
                    if (decodeCountBit_ == t.min_count_bit) {
                        return extractData();
                    }
                    break;
                }
                teLast_ = duration;
                parserStep_ = StepCheckDuration;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepCheckDuration:
            if (level) {
                if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_long) < t.te_delta)) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if (
                    (DURATION_DIFF(teLast_, t.te_long) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    addBit(1);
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

    static void unpack(uint64_t data, uint8_t p[7]) {
        uint64_t payload = ((uint64_t)((data >> 30) & 0xFFF) << 32) | (uint32_t)(data << 2);
        for (uint8_t i = 0; i < 7; i++) {
            p[i] = (uint8_t)(payload >> (0x30u - 8u * i));
        }
    }

    static void unscramble(uint8_t p[7]) {
        uint8_t carry = 0;
        for (uint8_t round = 0; round < 3; round++) {
            for (uint8_t i = 2; i <= 6; i++) {
                uint8_t cur = p[i];
                p[i] = (uint8_t)((carry << 7) | (cur >> 1));
                carry = cur & 1;
            }
        }

        p[0] = pp_reverse8(p[0]);
        uint8_t t2 = p[2] & 0xDF;
        p[1] = pp_reverse8(p[1]);
        p[3] = pp_reverse8(p[3]);
        p[4] = pp_reverse8(p[4]);
        uint8_t swapped = (uint8_t)((t2 << 4) | (t2 >> 4));
        p[2] = pp_reverse8((uint8_t)~swapped);

        uint8_t p6 = p[6];
        p[5] = pp_reverse8(p[5]);
        if (p6 & 1) p[5] ^= 1;

        uint8_t tt = (uint8_t)(((uint8_t)(p[5] * 21) + 1) * 21);
        uint8_t x = pp_reverse8(p6);
        uint8_t n = (uint8_t)(tt + 1);
        if (n != 0) {
            uint8_t limit = (uint8_t)~tt;
            uint8_t i = 0;
            do {
                x = (uint8_t)(x * 21 + 1);
                i++;
            } while (limit > i);
        }
        p[5] = n ^ 0xA7;
        p[6] = x ^ 0x69;
    }

    static uint8_t btnFromRaw(uint8_t raw) {
        static const uint8_t btn_map[8] = {0x04, 0x00, 0x00, 0x00, 0x03, 0x00, 0x02, 0x01};
        uint8_t idx = (uint8_t)((raw & 0x0F) - 7);
        return (idx <= 7) ? btn_map[idx] : 0;
    }

    bool extractData() {
        uint64_t data = decodeData_;
        uint8_t p[7];
        unpack(data, p);
        unscramble(p);

        uint32_t serial = (((uint32_t)p[1] & 0xF0) << 8) | p[3] |
                          (((uint32_t)p[4] << 12) & 0xF0000) | (((uint32_t)p[2] & 0x0F) << 8) |
                          (((uint32_t)p[2] & 0x80) << 13);
        uint8_t btn = btnFromRaw(p[4]);
        uint16_t cnt = (uint16_t)(p[5] | (p[6] << 8));

        result_.data = data & 0x3FFFFFFFFFFULL;
        result_.dataBits = 42;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = serial;
        result_.button = btn;
        result_.counter = cnt;
        result_.encrypted = false;
        result_.canEmulate = false;

        parserStep_ = StepReset;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPPrastel)
