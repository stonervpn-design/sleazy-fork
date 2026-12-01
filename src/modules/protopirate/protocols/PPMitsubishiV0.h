#pragma once
/**
 * @file PPMitsubishiV0.h
 * @brief Mitsubishi V0 key fob protocol decoder.
 *
 * PWM pulse-pairs, te_short=250us, te_long=500us, te_delta=100. 96 data bits:
 *   bit1 = short HIGH + long LOW ; bit0 = long HIGH + short LOW.
 * The first 8 payload bytes are bitwise-inverted, then bytes 0..4 are XOR
 * de-obfuscated with a mask derived from the cleartext 16-bit counter
 * (payload[4],[5]). serial=be(b0..b3), cnt=counter, btn=payload[6].
 * Decode-only: upstream TX is an external encode plugin (enc_mitsubishi_v0).
 * Faithful port of valkyrie-firmware lib/subghz/protocols/mitsubishi_v0.c
 */

#include "PPProtocol.h"

class PPMitsubishiV0 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Mitsubishi";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {250, 500, 100, 80};
        return t;
    }

    void reset() override {
        resetDecoder();
        decoderState_ = StepReset;
        resetPayload();
    }

    bool feed(bool level, uint32_t duration) override {
        switch (decoderState_) {
        case StepReset:
            if (level) {
                teLast_ = duration;
                decoderState_ = StepDataCheck;
            }
            break;

        case StepDataSave:
            if (level) {
                teLast_ = duration;
                decoderState_ = StepDataCheck;
            } else {
                decoderState_ = StepReset;
                resetPayload();
            }
            break;

        case StepDataCheck:
            if (!level) {
                if (collectPair(teLast_, duration)) {
                    if (bitCount_ >= BIT_COUNT) {
                        bool found = publishFrame();
                        resetPayload();
                        decoderState_ = StepReset;
                        if (found) return true;
                    } else {
                        decoderState_ = StepDataSave;
                    }
                } else {
                    resetPayload();
                    decoderState_ = StepReset;
                }
            } else {
                teLast_ = duration;
            }
            break;
        }
        return false;
    }

private:
    enum { StepReset = 0, StepDataSave, StepDataCheck };
    static constexpr uint16_t BIT_COUNT = 96;

    uint8_t decoderState_ = StepReset;
    uint16_t bitCount_ = 0;
    uint8_t decodeData_[12] = {};

    void resetPayload() {
        bitCount_ = 0;
        memset(decodeData_, 0, sizeof(decodeData_));
    }

    bool collectPair(uint32_t high, uint32_t low) {
        bool bitValue;
        if (DURATION_DIFF(high, 250) < 100u && DURATION_DIFF(low, 500) < 100u) {
            bitValue = true;
        } else if (DURATION_DIFF(high, 500) < 100u && DURATION_DIFF(low, 250) < 100u) {
            bitValue = false;
        } else {
            return false;
        }

        uint16_t bitIndex = bitCount_;
        if (bitIndex < BIT_COUNT) {
            if (bitValue) {
                uint8_t byteIndex = bitIndex >> 3;
                uint8_t bitPos = 7 - (bitIndex & 0x07);
                decodeData_[byteIndex] |= (uint8_t)(1u << bitPos);
            }
            bitCount_++;
        }
        return true;
    }

    bool publishFrame() {
        uint8_t payload[12];
        memcpy(payload, decodeData_, sizeof(payload));

        for (uint8_t i = 0; i < 8; i++) payload[i] = (uint8_t)~payload[i];

        uint16_t counter = ((uint16_t)payload[4] << 8) | payload[5];
        uint8_t hi = (counter >> 8) & 0xFF;
        uint8_t lo = counter & 0xFF;
        uint8_t mask1 = (hi & 0xAA) | (lo & 0x55);
        uint8_t mask2 = (lo & 0xAA) | (hi & 0x55);
        uint8_t mask3 = mask1 ^ mask2;

        for (uint8_t i = 0; i < 5; i++) payload[i] ^= mask3;

        uint32_t serial = ((uint32_t)payload[0] << 24) | ((uint32_t)payload[1] << 16) |
                          ((uint32_t)payload[2] << 8) | payload[3];

        result_.data = ((uint64_t)serial << 24) | ((uint64_t)counter << 8) | (uint64_t)payload[6];
        result_.dataBits = bitCount_;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = serial;
        result_.counter = counter;
        result_.button = payload[6];
        result_.crcValid = true;  // no in-frame CRC in upstream
        result_.encrypted = false;
        result_.canEmulate = false;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPMitsubishiV0)
