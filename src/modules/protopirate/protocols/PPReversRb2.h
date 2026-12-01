#pragma once
/**
 * @file PPReversRb2.h
 * @brief Revers RB2 remote decoder.
 *
 * 64-bit Manchester @433.92 AM. te_short=250us, te_long=500us, te_delta=160us.
 * ~600us low preamble, then 4 short alternating edges arm the decoder (seed =
 * 0xF / 4 bits), then standard Flipper Manchester bits. A frame is accepted when
 * 64 bits are present with preamble byte (bits 55..48) == 0xFF and the low 10
 * bits (stop code) == 0x200.
 * Ported from Valkyrie revers_rb2.c (manchester_decoder inlined). Decode-only:
 * upstream TX is an external encode plugin (enc_revers_rb2).
 */

#include "PPProtocol.h"

class PPReversRb2 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Revers_RB2";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {250, 500, 160, 64};
        return t;
    }

    void reset() override {
        resetDecoder();
        headerCount_ = 0;
        manchState_ = MS_Mid1;
    }

    bool feed(bool level, uint32_t duration) override {
        auto& k = getTiming();

        switch (parserStep_) {
        case StepReset:
            if (!level && DURATION_DIFF(duration, 600) < k.te_delta) {
                parserStep_ = StepHeader;
                decodeData_ = 0;
                decodeCountBit_ = 0;
                headerCount_ = 0;
                teLast_ = 0;
                manchState_ = MS_Mid1;
            }
            break;

        case StepHeader:
            if (DURATION_DIFF(duration, k.te_short) < k.te_delta) {
                // Count a short edge only on each level alternation.
                if (!level) {
                    if (teLast_ == 1) headerCount_++;
                } else {
                    if (teLast_ == 0) headerCount_++;
                }
                teLast_ = level ? 1 : 0;
            } else {
                headerCount_ = 0;
                teLast_ = 0;
                parserStep_ = StepReset;
            }

            if (headerCount_ == 4) {
                headerCount_ = 0;
                decodeData_ = 0xF;
                decodeCountBit_ = 4;
                parserStep_ = StepDecoderData;
            }
            break;

        case StepDecoderData: {
            int ev = ME_Reset;
            if (!level) {
                if (DURATION_DIFF(duration, k.te_short) < k.te_delta) ev = ME_ShortLow;
                else if (DURATION_DIFF(duration, k.te_long) < k.te_delta) ev = ME_LongLow;
                else parserStep_ = StepReset;
            } else {
                if (DURATION_DIFF(duration, k.te_short) < k.te_delta) ev = ME_ShortHigh;
                else if (DURATION_DIFF(duration, k.te_long) < k.te_delta) ev = ME_LongHigh;
                else parserStep_ = StepReset;
            }
            if (ev != ME_Reset) {
                bool bit;
                if (manchAdvance(ev, bit)) {
                    if (revAddBit(bit)) {
                        parserStep_ = StepReset;
                        return true;
                    }
                }
            }
            break;
        }
        }
        return false;
    }

private:
    enum {
        StepReset = 0,
        StepHeader,
        StepDecoderData,
    };

    // Standard Flipper Manchester decoder (lib/toolbox/manchester_decoder).
    enum { ME_ShortLow = 0, ME_ShortHigh = 2, ME_LongLow = 4, ME_LongHigh = 6, ME_Reset = 8 };
    enum { MS_Start1 = 0, MS_Mid1 = 1, MS_Mid0 = 2, MS_Start0 = 3 };
    uint8_t manchState_ = MS_Mid1;

    bool manchAdvance(int event, bool& bit) {
        static const uint8_t transitions[4] = {0x01, 0x91, 0x9B, 0xFB};
        if (event == ME_Reset) { manchState_ = MS_Mid1; return false; }
        uint8_t ns = (uint8_t)((transitions[manchState_] >> event) & 0x3);
        if (ns == manchState_) { manchState_ = MS_Mid1; return false; }
        bool result = false;
        if (ns == MS_Mid0) { bit = false; result = true; }
        else if (ns == MS_Mid1) { bit = true; result = true; }
        manchState_ = ns;
        return result;
    }

    // Faithful port of subghz_protocol_decoder_revers_rb2_addbit.
    // Returns true when a complete, valid frame has been emitted.
    bool revAddBit(bool data) {
        decodeData_ = (decodeData_ << 1) | (data ? 1u : 0u);
        decodeCountBit_++;

        if (decodeCountBit_ >= 65) {
            decodeData_ = 0;
            decodeCountBit_ = 0;
            return false;
        }
        if (decodeCountBit_ < getTiming().min_count_bit) return false;

        uint16_t preamble = (decodeData_ >> 48) & 0xFF;
        uint16_t stopCode = (decodeData_ & 0x3FF);

        if (preamble == 0xFF && stopCode == 0x200) {
            bool found = extractData();
            decodeData_ = 0;
            decodeCountBit_ = 0;
            manchState_ = MS_Mid1;
            return found;
        }
        return false;
    }

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = 64;
        result_.serial = (uint32_t)(decodeData_ >> 10); // payload above the stop code
        result_.button = 0;
        result_.counter = 0;
        result_.crc = 0;
        result_.crcValid = false;
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.type = "Revers_RB2 64bit";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPReversRb2)
