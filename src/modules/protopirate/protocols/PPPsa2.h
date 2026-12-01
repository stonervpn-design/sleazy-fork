#pragma once
/**
 * @file PPPsa2.h
 * @brief PSA2 (Peugeot/Citroën) key fob protocol decoder.
 *
 * Dual-timing Manchester (standard 250/500µs and half 125/250µs), OOK/FM.
 * Long preamble (pattern_counter > ~0x46), then up to 80 Manchester data bits
 * (64-bit Key1 + 16-bit Key2). Uses the faithful Flipper Manchester FSM.
 * Mode 0x23: direct XOR-chain decrypt with checksum validation + second-stage
 * byte permutation recovers serial/counter/button/crc. Mode 0x36 is not
 * decrypted in the fast path upstream (only flagged). Decode-only: the TX
 * encoder is an external plugin, so generatePulseData is not implemented.
 * Ported from Valkyrie psa2.c.
 */

#include "PPProtocol.h"
#include "PPCommon.h"
#include <cstring>

class PPPsa2 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "PSA2";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {250, 500, 100, 128};
        return t;
    }

    void reset() override {
        resetDecoder();
        state_ = State0;
        statusFlag_ = 0;
        modeSerialize_ = 0;
        key1Low_ = 0; key1High_ = 0;
        key2Low_ = 0; key2High_ = 0;
        validationField_ = 0;
        decodeLow_ = 0; decodeHigh_ = 0;
        decodeBit_ = 0;
        patternCounter_ = 0;
        fmanch_ = 1;  // Manchester reset -> Mid1
        prevDuration_ = 0;
        decrypted_ = 0;
        decButton_ = 0; decSerial_ = 0; decCounter_ = 0; decCrc_ = 0;
        decSeed_ = 0; decType_ = 0;
        lastKey1Low_ = 0; lastKey1High_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        const uint32_t teS = 250, teL = 500, tol = 100;
        const uint32_t teHs = HALF_SHORT, teHl = HALF_LONG, tolH = 50;
        bool found = false;

        switch (state_) {
        case State0:
            if (!level) return found;
            decodeLow_ = 0; decodeHigh_ = 0;
            patternCounter_ = 0;
            decodeBit_ = 0;
            modeSerialize_ = 0;
            prevDuration_ = duration;
            fmanch_ = 1;  // reset
            if (near(duration, teS, tol)) {
                state_ = State1;
            } else if (near(duration, teHs, tolH)) {
                state_ = State3;
            }
            break;

        case State1:
            if (level) return found;
            if (near(duration, teS, tol)) {
                if (near(prevDuration_, teS, tol)) patternCounter_++;
                prevDuration_ = duration;
                return found;
            }
            if (near(duration, teL, tol)) {
                if (patternCounter_ > 0x46) {
                    decodeLow_ = 0; decodeHigh_ = 0; decodeBit_ = 0;
                    fmanch_ = 1;  // reset
                    state_ = State2;
                }
                patternCounter_ = 0;
                prevDuration_ = duration;
                return found;
            }
            state_ = State0;
            patternCounter_ = 0;
            break;

        case State2: {
            if (decodeBit_ >= MAX_BITS) {
                state_ = State0;
                break;
            }
            if (level && decodeBit_ == KEY2_BITS) {
                if (near(duration, 1000, 199)) {
                    found = completeFrame(1);
                    state_ = State0;
                    return found;
                }
            }

            uint8_t mcEvent = 0;
            bool process = false;
            if (near(duration, teS, tol)) {
                mcEvent = (uint8_t)(((level ^ 1) & 0x7F) << 1);
                process = true;
            } else if (near(duration, teL, tol)) {
                mcEvent = level ? 4 : 6;
                process = true;
            } else {
                if (!level && near(duration, 1000, 199)) {
                    if (decodeBit_ == KEY2_BITS && (validationField_ & 0xF) == VALID_NIBBLE) {
                        found = completeFrame(1);
                        state_ = State0;
                        return found;
                    }
                }
                return found;
            }

            if (process && decodeBit_ < KEY2_BITS) {
                bool bit;
                if (manchAdvance(mcEvent, bit)) {
                    uint32_t carry = (decodeLow_ >> 31) & 1;
                    decodeLow_ = (decodeLow_ << 1) | (bit ? 1 : 0);
                    decodeHigh_ = (decodeHigh_ << 1) | carry;
                    decodeBit_++;
                    if (decodeBit_ == KEY1_BITS) {
                        key1Low_ = decodeLow_;
                        key1High_ = decodeHigh_;
                        decodeLow_ = 0; decodeHigh_ = 0;
                    }
                }
            }
            if (!level) return found;
            break;
        }

        case State3:
            if (level) return found;
            if (near(duration, teHs, tolH)) {
                if (near(prevDuration_, teHs, tolH)) patternCounter_++;
                else patternCounter_ = 0;
                prevDuration_ = duration;
                return found;
            }
            if (duration >= teHl && duration < 0x12C) {
                if (patternCounter_ > 0x45) {
                    decodeLow_ = 0; decodeHigh_ = 0; decodeBit_ = 0;
                    fmanch_ = 1;  // reset
                    state_ = State4;
                }
                patternCounter_ = 0;
                prevDuration_ = duration;
                return found;
            }
            state_ = State0;
            break;

        case State4: {
            if (decodeBit_ >= MAX_BITS) {
                state_ = State0;
                break;
            }
            if (!level) {
                uint8_t mcEvent;
                if (near(duration, teHs, tolH)) {
                    mcEvent = (uint8_t)(((level ^ 1) & 0x7F) << 1);
                } else if (duration >= teHl && duration < 0x12C) {
                    mcEvent = level ? 4 : 6;
                } else {
                    return found;
                }

                bool bit;
                if (manchAdvance(mcEvent, bit)) {
                    uint32_t carry = (decodeLow_ >> 31) & 1;
                    decodeLow_ = (decodeLow_ << 1) | (bit ? 1 : 0);
                    decodeHigh_ = (decodeHigh_ << 1) | carry;
                    decodeBit_++;
                    if (decodeBit_ == KEY1_BITS) {
                        key1Low_ = decodeLow_;
                        key1High_ = decodeHigh_;
                        decodeLow_ = 0; decodeHigh_ = 0;
                    }
                }
            } else {
                if (near(duration, 500, 99)) {
                    if (decodeBit_ != KEY2_BITS) return found;
                    found = completeFrame(2);
                    state_ = State0;
                    return found;
                }
            }
            break;
        }
        }

        prevDuration_ = duration;
        return found;
    }

private:
    static constexpr uint32_t HALF_SHORT = 125;
    static constexpr uint32_t HALF_LONG = 250;
    static constexpr uint8_t VALID_NIBBLE = 0xA;
    static constexpr uint8_t KEY1_BITS = 64;
    static constexpr uint8_t KEY2_BITS = 80;
    static constexpr uint8_t MAX_BITS = 121;
    static constexpr uint8_t MODE_23 = 0x23;
    static constexpr uint8_t MODE_36 = 0x36;

    enum { State0 = 0, State1, State2, State3, State4 };

    uint32_t state_ = State0;
    uint32_t prevDuration_ = 0;
    uint32_t decodeLow_ = 0, decodeHigh_ = 0;
    uint8_t decodeBit_ = 0;
    uint32_t key1Low_ = 0, key1High_ = 0;
    uint16_t validationField_ = 0;
    uint32_t key2Low_ = 0, key2High_ = 0;
    uint32_t statusFlag_ = 0;
    uint8_t modeSerialize_ = 0;
    uint16_t decrypted_ = 0;
    uint8_t decButton_ = 0;
    uint32_t decSerial_ = 0, decCounter_ = 0;
    uint16_t decCrc_ = 0;
    uint32_t decSeed_ = 0;
    uint8_t decType_ = 0;
    uint16_t patternCounter_ = 0;
    uint32_t lastKey1Low_ = 0, lastKey1High_ = 0;

    // ──── Faithful Flipper Manchester decoder ────
    uint8_t fmanch_ = 1;
    bool manchAdvance(int event, bool& bit) {
        static const uint8_t trans[4] = {0b00000001, 0b10010001, 0b10011011, 0b11111011};
        uint8_t ns = (uint8_t)((trans[fmanch_] >> event) & 0x3);
        if (ns == fmanch_) { fmanch_ = 1; return false; }
        fmanch_ = ns;
        if (ns == 2) { bit = false; return true; }
        if (ns == 1) { bit = true; return true; }
        return false;
    }

    static bool near(uint32_t dur, uint32_t target, uint32_t tol) {
        return (dur >= target - tol) && (dur <= target + tol);
    }

    // ──── Mode 0x23 XOR decrypt helpers (port of psa2.c) ────
    static void setupByteBuffer(uint8_t* buf, uint32_t k1l, uint32_t k1h, uint32_t k2l) {
        for (int i = 0; i < 8; i++) {
            int shift = i * 8;
            uint8_t b = (shift < 32) ? (uint8_t)(k1l >> shift) : (uint8_t)(k1h >> (shift - 32));
            buf[7 - i] = b;
        }
        buf[9] = (uint8_t)(k2l & 0xFF);
        buf[8] = (uint8_t)((k2l >> 8) & 0xFF);
    }

    static void calculateChecksum(uint8_t* buf) {
        uint32_t sum = 0;
        for (int i = 2; i < 8; i++) sum += (buf[i] & 0xF) + ((buf[i] >> 4) & 0xF);
        buf[11] = (uint8_t)((sum * 0x10) & 0xFF);
    }

    static void copyReverse(uint8_t* t, const uint8_t* s) {
        t[0] = s[5]; t[1] = s[4];
        t[2] = s[3]; t[3] = s[2];
        t[4] = s[9]; t[5] = s[8];
        t[6] = s[7]; t[7] = s[6];
    }

    static void secondStageXor(uint8_t* buf) {
        uint8_t t[8];
        copyReverse(t, buf);
        buf[2] = t[0] ^ t[6];
        buf[3] = t[2] ^ t[0];
        buf[4] = t[6] ^ t[3];
        buf[5] = t[7] ^ t[1];
        buf[6] = t[3] ^ t[1];
        buf[7] = t[6] ^ t[4] ^ t[5];
    }

    bool directXorDecrypt() {
        uint8_t buf[48] = {0};
        setupByteBuffer(buf, key1Low_, key1High_, key2Low_);
        calculateChecksum(buf);
        uint8_t checksum = buf[11];
        uint8_t key2High = buf[8];
        uint8_t validation = (checksum ^ key2High) & 0xF0;
        if (validation == 0) {
            buf[8] = (buf[8] & 0x0F) | (checksum & 0xF0);
            buf[13] = buf[9] ^ buf[8];
            secondStageXor(buf);
            decButton_ = buf[8] & 0xF;
            decSerial_ = ((uint32_t)buf[2] << 16) | ((uint32_t)buf[3] << 8) | buf[4];
            decCounter_ = (uint32_t)buf[6] | ((uint32_t)buf[5] << 8);
            decCrc_ = buf[7];
            decType_ = MODE_23;
            decSeed_ = decSerial_;
            return true;
        }
        return false;
    }

    void decryptFast() {
        if (directXorDecrypt()) {
            modeSerialize_ = MODE_23;
            decrypted_ = 0x50;
        } else {
            decrypted_ = 0x00;
            modeSerialize_ = MODE_36;
        }
    }

    bool completeFrame(uint8_t serializeMode) {
        validationField_ = (uint16_t)(decodeLow_ & 0xFFFF);
        key2Low_ = decodeLow_;
        key2High_ = decodeHigh_;
        modeSerialize_ = serializeMode;
        statusFlag_ = 0x80;

        decryptFast();

        if (decrypted_ != 0x50 && (validationField_ & 0xF) != VALID_NIBBLE) {
            decodeLow_ = 0; decodeHigh_ = 0; decodeBit_ = 0;
            return false;
        }

        // De-dup identical key1.
        bool dup = (key1Low_ == lastKey1Low_ && key1High_ == lastKey1High_);
        decodeLow_ = 0; decodeHigh_ = 0; decodeBit_ = 0;
        if (dup) return false;
        lastKey1Low_ = key1Low_;
        lastKey1High_ = key1High_;

        result_.data = ((uint64_t)key1High_ << 32) | key1Low_;
        result_.data2 = validationField_;
        result_.dataBits = 80;
        result_.protocolName = PROTOCOL_NAME;
        result_.encrypted = true;
        result_.canEmulate = false;

        if (decrypted_ == 0x50) {
            result_.serial = decSerial_;
            result_.counter = decCounter_;
            result_.button = decButton_;
            result_.crc = (uint8_t)decCrc_;
            result_.crcValid = true;
            result_.type = "Mode 0x23 (XOR)";
        } else {
            result_.crcValid = false;
            result_.type = "Mode 0x36 (encrypted)";
        }
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPPsa2)
