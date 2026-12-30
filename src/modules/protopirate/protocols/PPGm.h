#pragma once
/**
 * @file PPGm.h
 * @brief GM (General Motors) key fob protocol decoder.
 *
 * OOK, pulse-width on the LOW gaps: te_short=300us -> bit 0, te_long=500us ->
 * bit 1. 112-bit (14-byte) frame. Validation: raw[0]==0xFF, button nibble-sum
 * check, and a full 13-byte additive checksum. Fields: id(32), sequence(24),
 * button(3). The raw 14 bytes are exposed (8 in data, 6 in data2).
 * Decode-only (upstream encoder is an external SD plugin, "enc_gm").
 * Ported from Valkyrie gm.c.
 */

#include "PPProtocol.h"
#include "PPCommon.h"
#include <cstring>

class PPGm : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "GM";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {TE_SHORT, TE_LONG, TE_DELTA, WIRE_BITS};
        return t;
    }

    void reset() override {
        resetDecoder();
        lastRawValid_ = false;
        memset(rawData_, 0, sizeof(rawData_));
        memset(lastRawData_, 0, sizeof(lastRawData_));
        dataReset();
    }

    bool feed(bool level, uint32_t duration) override {
        found_ = false;

        switch(parserStep_) {
        case StepReset:
            if(level && duration >= PULSE_MIN_US && duration <= PULSE_MAX_US) {
                parserStep_ = StepData;
                dataReset();
            }
            break;

        case StepData:
            if(level) {
                if(duration < PULSE_MIN_US || duration > PULSE_MAX_US) {
                    report();
                    parserStep_ = StepReset;
                    dataReset();
                }
            } else {
                if(duration >= RESET_US) {
                    report();
                    parserStep_ = StepReset;
                    dataReset();
                } else if(DURATION_DIFF(duration, TE_SHORT) < TE_DELTA) {
                    pushBit(false);
                    if(bitCount_ >= WIRE_BITS) report();
                } else if(DURATION_DIFF(duration, TE_LONG) < TE_DELTA) {
                    pushBit(true);
                    if(bitCount_ >= WIRE_BITS) report();
                } else {
                    report();
                    parserStep_ = StepReset;
                    dataReset();
                }
            }
            break;
        }
        return found_;
    }

private:
    static constexpr uint32_t TE_SHORT = 300;
    static constexpr uint32_t TE_LONG  = 500;
    static constexpr uint32_t TE_DELTA = 120;
    static constexpr uint32_t PULSE_MIN_US = 100;
    static constexpr uint32_t PULSE_MAX_US = 1000;
    static constexpr uint32_t RESET_US = 12000;
    static constexpr uint8_t  WIRE_BYTES = 14;
    static constexpr uint16_t WIRE_BITS = 112;

    enum { StepReset = 0, StepData };

    uint8_t  bits_[WIRE_BYTES] = {0};
    uint16_t bitCount_ = 0;
    uint8_t  rawData_[WIRE_BYTES] = {0};
    uint8_t  lastRawData_[WIRE_BYTES] = {0};
    bool     lastRawValid_ = false;
    bool     found_ = false;

    void dataReset() {
        bitCount_ = 0;
        memset(bits_, 0, sizeof(bits_));
    }

    void pushBit(bool bit) {
        uint8_t carry = bit ? 1u : 0u;
        for(int i = (int)WIRE_BYTES - 1; i >= 0; i--) {
            const uint8_t newCarry = (uint8_t)((bits_[i] >> 7) & 1);
            bits_[i] = (uint8_t)((bits_[i] << 1) | carry);
            carry = newCarry;
        }
        if(bitCount_ < 0xFFFF) bitCount_++;
    }

    static uint32_t addNibbles(const uint8_t* b, size_t n) {
        uint32_t sum = 0;
        for(size_t i = 0; i < n; i++) sum += (uint32_t)(b[i] >> 4) + (uint32_t)(b[i] & 0x0F);
        return sum;
    }
    static uint32_t addBytes(const uint8_t* b, size_t n) {
        uint32_t sum = 0;
        for(size_t i = 0; i < n; i++) sum += b[i];
        return sum;
    }

    static bool frameValid(const uint8_t raw[WIRE_BYTES]) {
        if(raw[0] != 0xFF) return false;
        const uint32_t btnCk = addNibbles(&raw[2], 1);
        if(btnCk == 0 || (btnCk & 0x0F) != 0) return false;
        const uint32_t fullCk = addBytes(&raw[1], 13);
        if(fullCk == 0 || (fullCk & 0xFF) != 0) return false;
        return true;
    }

    static uint32_t gmId(const uint8_t raw[WIRE_BYTES]) {
        return ((uint32_t)raw[3] << 24) | ((uint32_t)raw[4] << 16) |
               ((uint32_t)raw[5] << 8) | raw[6];
    }
    static uint32_t gmSequence(const uint8_t raw[WIRE_BYTES]) {
        return ((uint32_t)raw[7] << 16) | ((uint32_t)raw[8] << 8) | raw[9];
    }
    static uint8_t gmButton(const uint8_t raw[WIRE_BYTES]) {
        return (uint8_t)(raw[2] & 0x07);
    }

    void report() {
        if(bitCount_ < WIRE_BITS) return;
        if(!frameValid(bits_)) return;
        if(lastRawValid_ && memcmp(lastRawData_, bits_, WIRE_BYTES) == 0) return;

        memcpy(rawData_, bits_, WIRE_BYTES);
        memcpy(lastRawData_, bits_, WIRE_BYTES);
        lastRawValid_ = true;

        uint32_t serial = gmId(rawData_);
        uint32_t cnt = gmSequence(rawData_);  // sequence is 24-bit; 16-bit mask dropped the top byte

        uint64_t d = 0;
        for(int i = 0; i < 8; i++) d = (d << 8) | rawData_[i];
        uint64_t d2 = 0;
        for(int i = 8; i < 14; i++) d2 = (d2 << 8) | rawData_[i];

        result_.data = d;
        result_.data2 = d2;
        result_.dataBits = WIRE_BITS;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = serial;
        result_.button = gmButton(rawData_);
        result_.counter = cnt;
        result_.crc = 0;
        result_.crcValid = true;   // additive checksums passed in frameValid
        result_.type = nullptr;
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.presetName = "AM650";
        found_ = true;
    }
};

PP_REGISTER_PROTOCOL(PPGm)
