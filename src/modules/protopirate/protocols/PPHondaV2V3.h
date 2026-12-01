#pragma once
/**
 * @file PPHondaV2V3.h
 * @brief Combined Honda V2/V3 key fob protocol decoder.
 *
 * One protocol, variant auto-detected at runtime from timing:
 *   V2: Manchester te_short=96us, ~148-bit frame, 6-byte sync pattern.
 *   V3: Manchester te_short=250us, 120-bit frame, 0x6A sync + CRC-16 gate.
 * 2-FSK modulation. Decode-only (upstream encoder is an external SD plugin,
 * "enc_honda_v2_v3" — no simple inline encoder to port).
 * Ported from Valkyrie honda_v2_v3.c.
 */

#include "PPProtocol.h"
#include "PPCommon.h"
#include <cstring>

class PPHondaV2V3 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "HondaV2&V3";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        // V3 timing (also the broader window); V2 uses 96/192 internally.
        static const PPTimingConst t = {V3_TE_SHORT, V3_TE_LONG, V3_TE_DELTA,
                                        V3_MIN_FRAME_BITS};
        return t;
    }

    void reset() override {
        resetDecoder();
        variant_ = VariantV2;
        manchState_ = 1;
        bitCount_ = 0;
        memset(bits_, 0, sizeof(bits_));
    }

    bool feed(bool level, uint32_t duration) override {
        found_ = false;

        switch(parserStep_) {
        case StepReset: {
            int best = -1;
            uint32_t bestDiff = 0xFFFFFFFFu;
            for(int i = 0; i < VARIANT_COUNT; i++) {
                uint32_t diff = DURATION_DIFF(duration, params_[i].te_short);
                if(diff <= params_[i].te_delta && diff < bestDiff) {
                    bestDiff = diff; best = i;
                }
            }
            if(best < 0) {
                for(int i = 0; i < VARIANT_COUNT; i++) {
                    uint32_t diff = DURATION_DIFF(duration, params_[i].te_long);
                    if(diff <= params_[i].te_delta && diff < bestDiff) {
                        bestDiff = diff; best = i;
                    }
                }
            }
            if(best >= 0) {
                variant_ = params_[best].variant;
                parserStep_ = StepData;
                manchState_ = 1;
                bitCount_ = 0;
                decodeTiming(level, duration);
            }
        } break;

        case StepData: {
            const Params& p = params_[variantIdx(variant_)];
            if(duration > p.min_gap) {
                if(bitCount_ >= p.min_count_bit) processFrame();
                parserStep_ = StepReset;
                bitCount_ = 0;
                manchState_ = 1;
                return found_;
            }
            decodeTiming(level, duration);
        } break;

        default:
            parserStep_ = StepReset;
            break;
        }
        return found_;
    }

private:
    enum { VariantV2 = 2, VariantV3 = 3 };
    enum { StepReset = 0, StepData = 1 };

    // V2 timing
    static constexpr uint32_t V2_TE_SHORT = 96;
    static constexpr uint32_t V2_TE_LONG  = 192;
    static constexpr uint32_t V2_TE_DELTA = 50;
    static constexpr uint32_t V2_MIN_GAP  = 500;
    static constexpr uint16_t V2_FRAME_BITS = 148;
    static constexpr uint16_t V2_MIN_FRAME_BITS = 100;
    static constexpr uint16_t V2_MAX_BITS = 200;
    static constexpr uint8_t  V2_SYNC_BYTES = 6;
    static constexpr uint8_t  V2_DATA_BYTES = 13;

    // V3 timing
    static constexpr uint32_t V3_TE_SHORT = 250;
    static constexpr uint32_t V3_TE_LONG  = 500;
    static constexpr uint32_t V3_TE_DELTA = 80;
    static constexpr uint32_t V3_MIN_GAP  = 1500;
    static constexpr uint16_t V3_FRAME_BITS = 120;
    static constexpr uint16_t V3_MIN_FRAME_BITS = 100;
    static constexpr uint16_t V3_MAX_BITS = 200;
    static constexpr uint8_t  V3_SYNC_BYTE = 0x6A;
    static constexpr uint8_t  V3_TOTAL_BYTES = 15;

    struct Params {
        uint8_t  variant;
        uint32_t te_short, te_long, te_delta;
        uint32_t min_gap;
        uint16_t frame_bits;
        uint16_t max_bits;
        uint16_t min_count_bit;
        const char* display_name;
    };

    static constexpr int VARIANT_COUNT = 2;
    static inline const Params params_[VARIANT_COUNT] = {
        {VariantV2, V2_TE_SHORT, V2_TE_LONG, V2_TE_DELTA, V2_MIN_GAP,
         V2_FRAME_BITS, V2_MAX_BITS, V2_MIN_FRAME_BITS, "Honda V2"},
        {VariantV3, V3_TE_SHORT, V3_TE_LONG, V3_TE_DELTA, V3_MIN_GAP,
         V3_FRAME_BITS, V3_MAX_BITS, V3_MIN_FRAME_BITS, "Honda V3"},
    };
    static int variantIdx(uint8_t v) { return (v == VariantV2) ? 0 : 1; }

    uint8_t  variant_ = VariantV2;
    uint8_t  manchState_ = 1;
    uint8_t  bits_[200] = {0};
    uint16_t bitCount_ = 0;
    bool     found_ = false;

    // Standard Flipper Manchester LUT (lib/toolbox/manchester_decoder).
    static bool manchesterDecode(uint8_t* state, uint8_t timingType, uint8_t* bitOut) {
        static const uint8_t table[4] = {0x01, 0x91, 0x9B, 0xFB};
        if(timingType == 8) { *state = 1; return false; }
        if(*state >= 4) { *state = 1; return false; }
        uint8_t entry = table[*state];
        uint8_t newState = (entry >> timingType) & 0x3;
        if(*state == newState) return false;
        *state = newState;
        if(newState == 2) { if(bitOut) *bitOut = 0; return true; }
        if(newState == 1) { if(bitOut) *bitOut = 1; return true; }
        return false;
    }

    static const uint8_t* v2SyncPattern() {
        static const uint8_t pat[V2_SYNC_BYTES] = {0x0E, 0x1E, 0x1E, 0x1E, 0x0D, 0x6C};
        return pat;
    }

    static bool v2ValidateButtons(uint8_t b1, uint8_t b2) {
        if(b1 == 0x40 && b2 == 0x20) return true;  // Lock
        if(b1 == 0x41 && b2 == 0x40) return true;  // Unlock
        if(b1 == 0x41 && b2 == 0x20) return true;  // Unlock RTX
        if(b1 == 0x40 && b2 == 0x60) return true;  // Trunk
        return false;
    }

    // V3 CRC-16 MSB poly=0x2627 over frame[1..13], then 8-bit extraction.
    static uint8_t v3ComputeCrc(const uint8_t* frame) {
        uint16_t crc = 0;
        for(int i = 1; i < 14; i++) {
            crc ^= (uint16_t)frame[i] << 8;
            for(int j = 0; j < 8; j++)
                crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x2627) : (uint16_t)(crc << 1);
        }
        static const uint16_t masks[8] = {
            0x8181, 0x4141, 0x2121, 0x80F2, 0xAF15, 0x0606, 0x0202, 0x0000};
        static const uint8_t constants = 0x1B;
        uint8_t result = 0;
        for(int b = 0; b < 8; b++) {
            uint16_t m = crc & masks[b];
            m ^= m >> 8; m ^= m >> 4; m ^= m >> 2; m ^= m >> 1;
            uint8_t parity = m & 1;
            result |= ((parity ^ ((constants >> (7 - b)) & 1)) << (7 - b));
        }
        return result;
    }

    void decodeTiming(bool level, uint32_t duration) {
        const Params& p = params_[variantIdx(variant_)];
        uint8_t timingType = 0;
        bool valid = false;
        if(DURATION_DIFF(duration, p.te_short) <= p.te_delta) {
            timingType = level ? 0 : 2; valid = true;
        } else if(DURATION_DIFF(duration, p.te_long) <= p.te_delta) {
            timingType = level ? 4 : 6; valid = true;
        }

        if(valid) {
            uint8_t bitValue = 0;
            if(manchesterDecode(&manchState_, timingType, &bitValue)) {
                if(bitCount_ < p.max_bits) bits_[bitCount_++] = bitValue;
                if(bitCount_ >= p.max_bits) {
                    processFrame();
                    parserStep_ = StepReset;
                    bitCount_ = 0;
                    manchState_ = 1;
                }
            }
        } else {
            if(bitCount_ >= p.min_count_bit) processFrame();
            parserStep_ = StepReset;
            bitCount_ = 0;
            manchState_ = 1;
        }
    }

    void processFrame() {
        uint16_t byteCount = (bitCount_ + 7) / 8;
        uint8_t raw[32];
        memset(raw, 0, sizeof(raw));
        for(uint16_t i = 0; i < bitCount_ && (i / 8) < sizeof(raw); i++)
            if(bits_[i]) raw[i / 8] |= (1 << (7 - (i % 8)));

        if(variant_ == VariantV2) {
            int syncOffset = -1;
            if(byteCount >= V2_SYNC_BYTES + V2_DATA_BYTES) {
                for(uint16_t off = 0;
                    off <= byteCount - V2_SYNC_BYTES - V2_DATA_BYTES; off++) {
                    bool match = true;
                    for(uint8_t s = 0; s < V2_SYNC_BYTES; s++)
                        if(raw[off + s] != v2SyncPattern()[s]) { match = false; break; }
                    if(match) { syncOffset = off; break; }
                }
            }

            const uint8_t* d = nullptr;
            if(syncOffset >= 0) {
                d = &raw[syncOffset + V2_SYNC_BYTES];
            } else {
                if(byteCount >= V2_DATA_BYTES) {
                    for(uint16_t off = 0; off <= byteCount - V2_DATA_BYTES; off++) {
                        if(v2ValidateButtons(raw[off + 3], raw[off + 4])) {
                            d = &raw[off]; break;
                        }
                    }
                }
                if(!d) return;
            }

            uint32_t serial = ((uint32_t)d[0] << 16) | ((uint32_t)d[1] << 8) | d[2];
            uint8_t btn1 = d[3], btn2 = d[4];
            uint8_t counter = d[7];
            uint32_t rolling = ((uint32_t)d[8] << 24) | ((uint32_t)d[9] << 16) |
                               ((uint32_t)d[10] << 8) | d[11];
            if(!v2ValidateButtons(btn1, btn2)) return;

            result_.data = ((uint64_t)(serial & 0xFFFFFF) << 40) |
                           ((uint64_t)counter << 32) | rolling;
            result_.data2 = 0;
            result_.dataBits = V2_FRAME_BITS;
            result_.serial = serial;
            result_.button = btn2;
            result_.counter = counter;
            result_.crc = 0;
            result_.crcValid = false;
            result_.type = "Honda V2";
        } else {  // VariantV3
            while(byteCount > V3_TOTAL_BYTES && raw[byteCount - 1] == 0x55) byteCount--;
            if(byteCount < V3_TOTAL_BYTES) return;

            int syncIdx = -1;
            for(uint16_t i = 0; i <= byteCount - V3_TOTAL_BYTES; i++)
                if(raw[i] == V3_SYNC_BYTE) { syncIdx = i; break; }
            if(syncIdx < 0) return;

            const uint8_t* d = &raw[syncIdx];
            uint8_t counter = d[1];
            uint8_t crc = d[14];
            if(v3ComputeCrc(d) != crc) return;   // CRC gate

            uint8_t rawBtn = d[4];
            uint8_t flags = d[5];
            bool isFixed = ((rawBtn & 0xF0) == 0x80) && (flags == 0x82 || flags == 0x83);
            uint8_t btnByte = 0;
            uint16_t serial = 0;
            if(isFixed) {
                serial = ((uint16_t)d[2] << 8) | d[3];
                btnByte = rawBtn;
            }

            result_.data = ((uint64_t)(serial & 0xFFFF) << 48) |
                           ((uint64_t)btnByte << 40) | ((uint64_t)counter << 32) |
                           ((uint64_t)crc << 24);
            result_.data2 = 0;
            result_.dataBits = V3_FRAME_BITS;
            result_.serial = serial;
            result_.button = btnByte;
            result_.counter = counter >> 2;
            result_.crc = crc;
            result_.crcValid = true;
            result_.type = "Honda V3";
        }

        result_.protocolName = PROTOCOL_NAME;
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.presetName = "FM476";
        found_ = true;
    }
};

PP_REGISTER_PROTOCOL(PPHondaV2V3)
