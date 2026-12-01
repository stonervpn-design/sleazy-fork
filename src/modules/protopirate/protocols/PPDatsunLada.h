#pragma once
/**
 * @file PPDatsunLada.h
 * @brief Datsun / Lada (Largus) key fob decoder with counter recovery.
 *
 * OOK, 88-bit (11-byte) frame, te_short=250us / te_long=500us, each level
 * inverted and short/long paired into bits with a runt-glue step. Serial and
 * button are in the clear; the rolling counter is recovered by the protocol's
 * own 32-round self-check cipher ("learn"), faithfully ported here, and the XOR
 * checksum (byte 10) gates the frame. TX is NOT implemented: the upstream
 * encoder rebuilds the air frame through the cipher and emits a multi-thousand
 * entry waveform (preamble + payload + a long tail sweep) that has no simple
 * static/PWM form to port — so canEmulate() is false and no encoder is emitted.
 * Ported from Valkyrie datsun_lada.c
 */

#include "PPProtocol.h"
#include "PPCommon.h"
#include <cstring>

class PPDatsunLada : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Datsun Lada";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {250, 500, 110, BITS};
        return t;
    }

    void reset() override {
        resetDecoder();
        std::memset(receiveData_, 0, sizeof(receiveData_));
        marker_ = false;
        glue_ = false;
    }

    bool feed(bool level, uint32_t duration) override {
        if (receivePulse(level, duration)) {
            std::memcpy(raw_, receiveData_, sizeof(raw_));
            return extractData();
        }
        return false;
    }

private:
    static constexpr uint8_t  FRAME_BYTES = 11;
    static constexpr uint32_t BITS = 88;
    static constexpr uint32_t COUNTER_MASK = 0x3FFF;

    uint8_t  receiveData_[FRAME_BYTES] = {0};
    uint8_t  raw_[FRAME_BYTES] = {0};
    bool     marker_ = false;
    bool     glue_ = false;
    uint32_t state_ = 0;
    bool     learnable_ = false;

    enum { StepReset = 0, StepData };

    static bool shortWidth(uint32_t w) { return w > 140U && w < 340U; }
    static bool longWidth(uint32_t w)  { return w > 360U && w < 750U; }

    // Faithful port of datsun_lada_receive. Returns true on a complete frame.
    bool receivePulse(bool level, uint32_t duration) {
        if (duration < 50) { glue_ = true; return false; }
        uint32_t previous = teLast_;
        if (glue_) { duration += previous; glue_ = false; }
        teLast_ = duration;
        level = !level;

        if (parserStep_ == StepReset) {
            decodeCountBit_ = 0;
            if (level && shortWidth(previous) && longWidth(duration)) {
                parserStep_ = StepData;
                marker_ = false;
                std::memset(receiveData_, 0, sizeof(receiveData_));
            }
            return false;
        }

        if (decodeCountBit_ == 0 && longWidth(previous) && shortWidth(duration)) {
            marker_ = false;
            return false;
        }

        if (shortWidth(duration) || longWidth(duration)) {
            if (shortWidth(duration) && marker_) {
                marker_ = false;
                return false;
            }
            if (decodeCountBit_ >= BITS) {
                parserStep_ = StepReset;
                decodeCountBit_ = 0;
                return false;
            }
            size_t byte = 10 - (decodeCountBit_ >> 3);
            if (level) receiveData_[byte] |= 1U << (7 - (decodeCountBit_ & 7));
            decodeCountBit_++;
            marker_ = true;
            return false;
        }

        bool found = decodeCountBit_ == BITS && checksum(receiveData_);
        parserStep_ = StepReset;
        decodeCountBit_ = 0;
        return found;
    }

    // ---- cipher (self-check "learn" recovers the rolling counter) ----
    static uint8_t cbit(uint8_t value, uint8_t index) { return (value >> index) & 1U; }
    static uint8_t cmask(uint8_t value) { return 1U << (value & 7U); }

    static bool predicate(const uint8_t* r) {
        uint8_t acc = cbit(r[10], 5) | (cbit(r[10], 4) << 1) | (cbit(r[10], 2) << 2);
        uint8_t flag = !!(cmask(acc) & (cbit(r[10], 1) ? 0x2C : 0x79));
        acc = cbit(r[9], 7) | (cbit(r[9], 3) << 1) | (cbit(r[9], 1) << 2);
        if (cmask(acc) & (cbit(r[9], 0) ? 0x66 : 0x71)) flag |= 2;
        acc = cbit(r[8], 6) | (cbit(r[8], 2) << 1) | (cbit(r[8], 0) << 2);
        if (cmask(acc) & (cbit(r[7], 5) ? 0x66 : 0x71)) flag |= 4;
        acc = cbit(r[7], 3) | (cbit(r[7], 2) << 1) | (cbit(r[7], 0) << 2);
        if (cmask(acc) & (cbit(r[6], 6) ? 0x66 : 0x71)) flag |= 8;
        acc = cbit(r[6], 5) | (cbit(r[5], 4) << 1) | (cbit(r[5], 3) << 2);
        uint8_t slot;
        if (cmask(acc) & (cbit(r[5], 1) ? 0x2C : 0x79)) {
            slot = cbit(flag, 3) ? 0x79 : 7;
        } else {
            slot = cbit(flag, 3) ? 0x28 : 0x7B;
        }
        return (cmask(flag) & slot) != 0;
    }

    static uint8_t loopCarry(const uint8_t* r) {
        uint8_t mixed = (r[10] & 0xB3) ^ (r[9] & 0x80) ^ (r[8] & 0x83) ^
                        (r[7] & 0x22) ^ (r[5] & 0x73);
        uint8_t carry = !!(cmask(mixed) & (cbit(mixed, 3) ? 0x69 : 0x96));
        mixed >>= 4;
        if (cmask(mixed) & (cbit(mixed, 3) ? 0x69 : 0x96)) carry ^= 1;
        return carry;
    }

    static uint32_t read32(const uint8_t* r) {
        return r[0] | ((uint32_t)r[1] << 8) | ((uint32_t)r[2] << 16) | ((uint32_t)r[3] << 24);
    }

    static void shiftLeft(uint8_t* r, size_t first, size_t last, uint8_t carry) {
        for (size_t i = first; i <= last; i++) {
            uint8_t next = r[i] >> 7;
            r[i] = (r[i] << 1) | (carry & 1U);
            carry = next;
        }
    }

    static void shiftRight(uint8_t* r) {
        for (size_t pass = 0; pass < 2; pass++) {
            uint8_t carry = 0;
            for (size_t i = 6; i > 0; i--) {
                uint8_t next = r[i] & 1U;
                r[i] = (r[i] >> 1) | (carry << 7);
                carry = next;
            }
        }
    }

    static void rounds(uint8_t* r, uint32_t* stack, uint32_t* state) {
        for (size_t i = 0; i < 32; i++) {
            uint8_t hit = predicate(r) ^ (*stack >> 31) ^ (*state >> 31);
            shiftLeft(r, 5, 10, hit);
            *stack <<= 1;
            *state = (*state << 1) | (*state >> 31);
        }
        for (size_t i = 0; i < 32; i++) {
            *stack = (*stack << 1) | predicate(r);
            uint8_t carry = loopCarry(r);
            shiftLeft(r, 5, 10, carry);
        }
    }

    static bool learn(const uint8_t* frame, uint32_t* state) {
        uint8_t r[11];
        std::memcpy(r, frame, sizeof(r));
        shiftRight(r);
        *state = r[5] | ((uint32_t)(r[6] & 3U) << 8) | ((uint32_t)((r[6] << 2) & 0xF0U) << 24);
        uint32_t stack = read32(r + 7);
        r[6] = 0x46;
        r[5] = 6;
        rounds(r, &stack, state);
        return stack == read32(r + 1);
    }

    static uint16_t counterOf(uint32_t state) {
        return (state & 0xFFU) | ((state >> 2) & 0x3F00U);
    }

    static bool checksum(const uint8_t* frame) {
        uint8_t sum = 0;
        for (size_t i = 0; i < 10; i++) sum ^= frame[i];
        return sum == frame[10];
    }

    bool extractData() {
        uint64_t data = 0;
        for (size_t i = 0; i < 8; i++) data = (data << 8) | raw_[10 - i];

        learnable_ = learn(raw_, &state_);

        result_.data = data;
        result_.dataBits = BITS;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = ((uint32_t)raw_[10] << 24) | ((uint32_t)raw_[9] << 16) |
                         ((uint32_t)raw_[8] << 8) | raw_[7];
        result_.button = raw_[6] & 0xF0U;
        result_.counter = learnable_ ? (counterOf(state_) & COUNTER_MASK) : 0;
        result_.crcValid = learnable_;
        result_.encrypted = true;
        result_.canEmulate = false;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPDatsunLada)
