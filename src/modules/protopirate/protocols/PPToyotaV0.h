#pragma once
/**
 * @file PPToyotaV0.h
 * @brief Toyota V0 key fob protocol decoder (encrypted 88-bit + complement).
 *
 * OOK Manchester @ ~314.35 MHz, te_short=750us, te_long=1500us.
 * Frame: 88 data bits, an 8-bit zero gap, then 88 complement bits (184 total).
 * Validator: data bit[i] XOR complement bit[i+96] == 1 (<=2 errors tolerated).
 * Data is a rolling cipher with no separable serial/button fields; the raw
 * 88 bits are exposed (64 in data, 24 left-aligned in data2).
 * Decode-only (upstream encoder is an external SD plugin, "enc_toyota_v0").
 * Ported from Valkyrie toyota_v0.c.
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPToyotaV0 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Toyota V0";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {TE_SHORT, TE_LONG, TE_DELTA, DATA_BITS};
        return t;
    }

    void reset() override {
        resetDecoder();
        preambleCount_ = 0;
        halfBit_ = false;
        bitCount_ = 0;
        data32_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        found_ = false;

        switch(parserStep_) {
        case StepReset:
            if(DURATION_DIFF(duration, TE_SHORT) <= TE_DELTA) {
                preambleCount_ = 1;
                parserStep_ = StepPreamble;
            }
            break;

        case StepPreamble:
            if(DURATION_DIFF(duration, TE_SHORT) <= TE_DELTA) {
                preambleCount_++;
            } else if(DURATION_DIFF(duration, TE_LONG) <= TE_DELTA &&
                      preambleCount_ >= MIN_PREAMBLE) {
                parserStep_ = StepData;
                bitCount_ = 0;
                halfBit_ = false;
                allBits_[bitCount_++] = level ? 1 : 0;  // trigger LONG = first bit
            } else {
                parserStep_ = StepReset;
                preambleCount_ = 0;
            }
            break;

        case StepData: {
            bool isShort = DURATION_DIFF(duration, TE_SHORT) <= TE_DELTA;
            bool isLong = DURATION_DIFF(duration, TE_LONG) <= TE_DELTA;

            if(isLong) {
                if(halfBit_) {
                    checkFrame();
                    parserStep_ = StepReset;
                    preambleCount_ = 0;
                } else {
                    if(bitCount_ < (uint16_t)(FRAME_BITS + 8))
                        allBits_[bitCount_++] = level ? 1 : 0;
                }
            } else if(isShort) {
                if(halfBit_) {
                    if(bitCount_ < (uint16_t)(FRAME_BITS + 8))
                        allBits_[bitCount_++] = level ? 1 : 0;
                    halfBit_ = false;
                } else {
                    halfBit_ = true;
                }
            } else {
                checkFrame();
                parserStep_ = StepReset;
                preambleCount_ = 0;
            }

            if(bitCount_ >= FRAME_BITS) {
                checkFrame();
                parserStep_ = StepReset;
                preambleCount_ = 0;
            }
        } break;

        default:
            parserStep_ = StepReset;
            break;
        }
        return found_;
    }

private:
    static constexpr uint32_t TE_SHORT = 750;
    static constexpr uint32_t TE_LONG  = 1500;
    static constexpr uint32_t TE_DELTA = 250;
    static constexpr uint16_t DATA_BITS   = 88;
    static constexpr uint16_t FRAME_BITS  = 184;  // 88 data + 8 gap + 88 complement
    static constexpr uint16_t MIN_PREAMBLE = 12;

    enum { StepReset = 0, StepPreamble, StepData };

    uint16_t preambleCount_ = 0;
    bool     halfBit_ = false;
    uint8_t  allBits_[FRAME_BITS + 8] = {0};
    uint16_t bitCount_ = 0;
    uint32_t data32_ = 0;
    bool     found_ = false;

    void checkFrame() {
        if(bitCount_ < FRAME_BITS) return;

        int errors = 0;
        for(int i = 0; i < DATA_BITS; i++)
            if((allBits_[i] ^ allBits_[i + 96]) != 1) errors++;
        if(errors > 2) return;

        uint64_t data = 0;
        for(int i = 0; i < 64; i++) data = (data << 1) | allBits_[i];

        data32_ = 0;
        for(int i = 64; i < DATA_BITS; i++) data32_ = (data32_ << 1) | allBits_[i];
        data32_ <<= (32 - (DATA_BITS - 64));  // left-align 24 bits

        result_.data = data;
        result_.data2 = data32_;
        result_.dataBits = DATA_BITS;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = 0;
        result_.button = 0;
        result_.counter = 0;
        result_.crc = 0;
        result_.crcValid = true;   // complement validation passed
        result_.type = nullptr;
        result_.encrypted = true;
        result_.canEmulate = false;
        result_.presetName = "AM650";
        found_ = true;
    }
};

PP_REGISTER_PROTOCOL(PPToyotaV0)
