#pragma once
/**
 * @file PPPeugotV0.h
 * @brief Peugeot V0 (PSA) key fob protocol decoder (80-bit encrypted rolling code).
 *
 * Manchester half-bit collection, ~220/440µs, OOK. A long run of preamble 1s
 * flows into an FE FF AD marker; 80 data bits follow FE (FFAD header + payload).
 * Payload is fully encrypted (no cleartext serial/counter). Decode-only: the raw
 * 80 bits are exposed as data (64) + data2 (16). No simple encoder upstream
 * (external plugin), so TX is not implemented.
 * Ported from Valkyrie peugot_v0.c.
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPPeugotV0 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Peugeot V0";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {TE_SHORT, TE_LONG, TE_DELTA, DATA_BITS};
        return t;
    }

    void reset() override {
        resetDecoder();
        bitCount_ = 0;
        halfBit_ = false;
        data16_ = 0;
        for (auto& b : allBits_) b = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        bool got = false;
        bool isShort = DURATION_DIFF(duration, TE_SHORT) <= TE_DELTA;
        bool isLong = DURATION_DIFF(duration, TE_LONG) <= TE_DELTA;

        if (isShort) {
            if (halfBit_) {
                if (bitCount_ < MAX_BITS) setBit(bitCount_++, level ? 1 : 0);
                halfBit_ = false;
            } else {
                halfBit_ = true;
            }
        } else if (isLong) {
            if (bitCount_ < MAX_BITS) setBit(bitCount_++, level ? 1 : 0);
            halfBit_ = false;
        } else {
            if (bitCount_ > 0) {
                got = processFrame();
                bitCount_ = 0;
                halfBit_ = false;
            }
        }

        if (bitCount_ >= MAX_BITS) {
            got = processFrame() || got;
            bitCount_ = 0;
            halfBit_ = false;
        }
        return got;
    }

private:
    static constexpr uint32_t TE_SHORT = 220;
    static constexpr uint32_t TE_LONG = 440;
    static constexpr uint32_t TE_DELTA = 100;
    static constexpr int DATA_BITS = 80;
    static constexpr int MAX_BITS = 256;
    static constexpr int MIN_PREAMBLE_BITS = 30;
    static constexpr int SYNC_LEN = 8;      // FE marker
    static constexpr int MIN_DATA_BITS = 70;
    static constexpr int SYNC_SEARCH_LEN = 24;

    uint8_t allBits_[32] = {0};  // 256 bits packed LSB-first
    uint16_t bitCount_ = 0;
    bool halfBit_ = false;
    uint16_t data16_ = 0;

    static uint8_t bitGet(const uint8_t* buf, int i) {
        return (uint8_t)((buf[i >> 3] >> (i & 7)) & 1U);
    }
    // NOTE: must NOT be named bitSet() — Arduino.h defines bitSet() as a
    // function-like macro, which rewrites both the declaration and every call
    // into garbage ("expected unqualified-id" / "lvalue required"). This broke
    // the whole firmware build whenever this decoder was compiled.
    void setBit(int i, uint32_t v) {
        if (v & 1U) allBits_[i >> 3] |= (uint8_t)(1U << (i & 7));
        else allBits_[i >> 3] &= (uint8_t)~(1U << (i & 7));
    }

    bool processFrame() {
        static const uint8_t syncPattern[SYNC_SEARCH_LEN] = {
            1,1,1,1,1,1,1,0,  // 0xFE
            1,1,1,1,1,1,1,1,  // 0xFF
            1,0,1,0,1,1,0,1   // 0xAD
        };
        if (bitCount_ < (SYNC_LEN + MIN_DATA_BITS)) return false;

        int syncPos = -1;
        int run = 0;
        for (int i = 0; i + SYNC_SEARCH_LEN <= (int)bitCount_; i++) {
            if (bitGet(allBits_, i) == 1) {
                run++;
                continue;
            }
            if (run >= (MIN_PREAMBLE_BITS + 7) && i >= 7) {
                int cand = i - 7;
                bool match = true;
                for (int j = 0; j < SYNC_SEARCH_LEN; j++) {
                    if (bitGet(allBits_, cand + j) != syncPattern[j]) {
                        match = false;
                        break;
                    }
                }
                if (match) {
                    syncPos = cand;
                    break;
                }
            }
            run = 0;
        }
        if (syncPos < 0) return false;

        int dataStart = syncPos + SYNC_LEN;
        int dataAvailable = (int)bitCount_ - dataStart;
        if (dataAvailable < DATA_BITS) return false;
        int dataBits = DATA_BITS;

        uint64_t data = 0;
        int bitsForData = (dataBits > 64) ? 64 : dataBits;
        for (int i = 0; i < bitsForData; i++) {
            data = (data << 1) | bitGet(allBits_, dataStart + i);
        }
        if (bitsForData < 64) data <<= (64 - bitsForData);

        uint16_t data16 = 0;
        if (dataBits > 64) {
            int extra = dataBits - 64;
            if (extra > 16) extra = 16;
            for (int i = 0; i < extra; i++) {
                data16 = (data16 << 1) | bitGet(allBits_, dataStart + 64 + i);
            }
            if (extra < 16) data16 <<= (16 - extra);
        }

        if ((data == 0 && data16 == 0) ||
            (data == 0xFFFFFFFFFFFFFFFFULL && data16 == 0xFFFF)) {
            return false;
        }

        data16_ = data16;
        result_.data = data;
        result_.data2 = data16;
        result_.dataBits = DATA_BITS;
        result_.protocolName = PROTOCOL_NAME;
        result_.encrypted = true;
        result_.canEmulate = false;
        result_.type = "PSA encrypted";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPPeugotV0)
