#pragma once
/**
 * @file PPUrmet.h
 * @brief Urmet intercom/gate remote decoder.
 *
 * Variable-length (16..40 byte) inverted-USART-over-PPM @433.92 AM, te=500us.
 * Live lock sequence: a Manchester burst (>=16 short edges) -> ~34ms inter-block
 * gap -> PPM preamble (H1 L1 H1 L11 sync) -> data as 1-te highs separated by
 * variable low gaps. Highs/lows are reassembled into an inverted 8N1 USART bit
 * stream, decoded to bytes, and validated against the Urmet nibble alphabet
 * (each nibble in {5,7,D,F}). The decoded key is the first up-to-8 bytes.
 * Ported from Valkyrie urmet.c (FlipperFormat serialize/get_string dropped).
 * Decode-only: upstream TX is an external encode plugin (enc_urmet).
 */

#include "PPProtocol.h"

class PPUrmet : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Urmet";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        // te_short / te_long are not used as a simple PWM pair here; expose te
        // and min bits for the timing registry.
        static const PPTimingConst t = {URMET_TE, URMET_TE * 2, URMET_TE_DELTA, URMET_MIN_BYTES * 8};
        return t;
    }

    void reset() override {
        resetDecoder();
        step_ = UrmetStepReset;
        pendingHigh_ = false;
        manEdges_ = 0;
        bitCnt_ = 0;
        // Keep last decoded raw_bytes / gaps (mirrors upstream reset).
    }

    bool feed(bool level, uint32_t duration) override {
        // Long lows: end of PPM data, or Manchester->PPM inter-block gap.
        if (!level && duration >= URMET_END_GAP_US) {
            if (step_ == UrmetStepData) {
                if (bitCnt_ < URMET_BITBUF) bitBuf_[bitCnt_++] = 0;
                return finish();
            } else if (step_ == UrmetStepManchester && manEdges_ >= URMET_MAN_MIN_EDGES &&
                       duration <= URMET_MAN_GAP_MAX_US) {
                step_ = UrmetStepArmed;
                manEdges_ = 0;
                pendingHigh_ = false;
            } else {
                abortDecode();
            }
            return false;
        }

        switch (step_) {
        case UrmetStepReset:
            if (isManchesterEdge(duration)) {
                step_ = UrmetStepManchester;
                manEdges_ = 1;
            }
            break;

        case UrmetStepManchester:
            if (isManchesterEdge(duration)) {
                if (manEdges_ < 0xFFF0) manEdges_++;
            } else if (isTe1(duration)) {
                abortDecode();
            } else {
                if (duration > URMET_MAN_EDGE_MAX_US * 2 && duration < URMET_END_GAP_US) {
                    abortDecode();
                }
            }
            break;

        case UrmetStepArmed:
            if (level && isTe1(duration)) {
                step_ = UrmetStepPreambleLow1;
            } else if (isManchesterEdge(duration)) {
                step_ = UrmetStepManchester;
                manEdges_ = 1;
            }
            break;

        case UrmetStepPreambleLow1:
            if (!level && isTe1(duration)) {
                step_ = UrmetStepPreambleHigh2;
            } else if (level && isTe1(duration)) {
                step_ = UrmetStepPreambleLow1;
            } else {
                abortDecode();
            }
            break;

        case UrmetStepPreambleHigh2:
            if (level && isTe1(duration)) {
                step_ = UrmetStepPreambleSync;
            } else {
                abortDecode();
            }
            break;

        case UrmetStepPreambleSync:
            if (!level && isSyncLow(duration)) {
                bitCnt_ = 0;
                rxGapCount_ = 0;
                pendingHigh_ = false;
                appendBits(true, 1);
                appendBits(false, 1);
                appendBits(true, 1);
                appendBits(false, URMET_SYNC_TE);
                appendGap(1);
                appendGap(URMET_SYNC_TE);
                step_ = UrmetStepData;
            } else if (level && isTe1(duration)) {
                step_ = UrmetStepPreambleLow1;
            } else {
                abortDecode();
            }
            break;

        case UrmetStepData:
            if (level) {
                if (!isTe1(duration) || pendingHigh_) {
                    abortDecode();
                    break;
                }
                pendingHigh_ = true;
                break;
            }
            if (!pendingHigh_) {
                if (duration > (uint32_t)URMET_TE * 2) abortDecode();
                break;
            }
            pendingHigh_ = false;
            {
                uint32_t gap = teCount(duration);
                if (gap < 1 || gap > 15) {
                    abortDecode();
                    break;
                }
                if (!appendGap((uint8_t)gap)) {
                    return finish();
                }
                appendBits(true, 1);
                appendBits(false, gap);
                if (bitCnt_ >= URMET_BITBUF || rxGapCount_ >= URMET_MAX_GAPS) {
                    return finish();
                }
            }
            break;

        default:
            abortDecode();
            break;
        }
        return false;
    }

private:
    static constexpr uint32_t URMET_TE = 500;
    static constexpr uint32_t URMET_TE_DELTA = 150;
    static constexpr uint32_t URMET_SYNC_TE = 11;
    static constexpr uint32_t URMET_SYNC_DELTA_TE = 3;
    static constexpr uint32_t URMET_END_GAP_US = 20000;
    static constexpr uint32_t URMET_MAN_EDGE_MIN_US = 40;
    static constexpr uint32_t URMET_MAN_EDGE_MAX_US = 280;
    static constexpr uint32_t URMET_MAN_MIN_EDGES = 16;
    static constexpr uint32_t URMET_MAN_GAP_MAX_US = 60000;
    static constexpr uint8_t URMET_MIN_BYTES = 16;
    static constexpr uint8_t URMET_MAX_BYTES = 40;
    static constexpr uint16_t URMET_MAX_GAPS = 192;
    static constexpr uint16_t URMET_BITBUF = 512;

    enum {
        UrmetStepReset = 0,
        UrmetStepManchester,
        UrmetStepArmed,
        UrmetStepPreambleLow1,
        UrmetStepPreambleHigh2,
        UrmetStepPreambleSync,
        UrmetStepData,
    };

    uint8_t step_ = UrmetStepReset;
    bool pendingHigh_ = false;
    uint16_t manEdges_ = 0;
    uint16_t bitCnt_ = 0;
    uint8_t bitBuf_[URMET_BITBUF] = {0};

    uint8_t rxGapCount_ = 0;
    uint8_t rxGaps_[URMET_MAX_GAPS] = {0};

    uint8_t gapCount_ = 0;
    uint8_t gaps_[URMET_MAX_GAPS] = {0};
    uint8_t rawBytes_[URMET_MAX_BYTES] = {0};
    uint8_t byteCount_ = 0;

    static bool isManchesterEdge(uint32_t d) {
        return d >= URMET_MAN_EDGE_MIN_US && d <= URMET_MAN_EDGE_MAX_US;
    }
    static bool isTe1(uint32_t d) {
        return DURATION_DIFF(d, URMET_TE) < URMET_TE_DELTA;
    }
    static bool isSyncLow(uint32_t d) {
        return DURATION_DIFF(d, URMET_TE * URMET_SYNC_TE) < URMET_TE * URMET_SYNC_DELTA_TE;
    }
    static uint32_t teCount(uint32_t d) {
        uint32_t n = (d + URMET_TE / 2) / URMET_TE;
        if (n < 1) n = 1;
        if (n > 20) n = 20;
        return n;
    }
    static bool nibbleOk(uint8_t b) {
        uint8_t hi = (b >> 4) & 0x0F, lo = b & 0x0F;
        return (hi == 0x5 || hi == 0x7 || hi == 0xD || hi == 0xF) &&
               (lo == 0x5 || lo == 0x7 || lo == 0xD || lo == 0xF);
    }
    static bool payloadPlausible(const uint8_t* bytes, uint8_t count) {
        if (count < URMET_MIN_BYTES || count > URMET_MAX_BYTES) return false;
        for (uint8_t i = 0; i < count; i++)
            if (!nibbleOk(bytes[i])) return false;
        return true;
    }
    static uint64_t bytesToKey(const uint8_t* bytes, uint8_t count) {
        uint64_t key = 0;
        uint8_t n = count < 8 ? count : 8;
        for (uint8_t i = 0; i < n; i++) key = (key << 8) | bytes[i];
        if (n < 8) key <<= (uint8_t)((8 - n) * 8);
        return key;
    }

    void appendBits(bool level, uint32_t n) {
        for (uint32_t i = 0; i < n && bitCnt_ < URMET_BITBUF; i++) {
            bitBuf_[bitCnt_++] = level ? 1 : 0;
        }
    }
    bool appendGap(uint8_t gapTe) {
        if (rxGapCount_ >= URMET_MAX_GAPS) return false;
        rxGaps_[rxGapCount_++] = gapTe;
        return true;
    }

    // Decode inverted USART 8N1 (idle low, start high, LSB first, wire-inverted).
    static uint8_t decodeInvUsart(const uint8_t* bits, uint16_t bitCnt, uint8_t* out,
                                  uint8_t outMax) {
        uint8_t n = 0;
        uint16_t i = 0;
        while (i < bitCnt && n < outMax) {
            if (bits[i] != 1) { i++; continue; }
            if (i > 0 && bits[i - 1] != 0) { i++; continue; }
            if ((uint16_t)(i + 9) >= bitCnt) break;
            uint8_t val = 0;
            for (uint8_t b = 0; b < 8; b++) {
                uint8_t wire = bits[i + 1 + b];
                val |= (uint8_t)((wire ? 0 : 1) << b);
            }
            if (bits[i + 9] != 0) { i++; continue; }
            out[n++] = val;
            i += 10;
            while (i < bitCnt && bits[i] == 0) i++;
        }
        return n;
    }

    void abortDecode() {
        step_ = UrmetStepReset;
        pendingHigh_ = false;
        manEdges_ = 0;
        bitCnt_ = 0;
        rxGapCount_ = 0;
        // Keep last accepted raw_bytes / gaps.
    }

    bool finish() {
        uint8_t decoded[URMET_MAX_BYTES];
        uint8_t n = decodeInvUsart(bitBuf_, bitCnt_, decoded, URMET_MAX_BYTES);

        bool found = false;
        if (payloadPlausible(decoded, n) && rxGapCount_ >= 2) {
            memcpy(rawBytes_, decoded, n);
            byteCount_ = n;
            memcpy(gaps_, rxGaps_, rxGapCount_);
            gapCount_ = rxGapCount_;

            result_.protocolName = PROTOCOL_NAME;
            result_.data = bytesToKey(decoded, n);
            result_.dataBits = (uint16_t)n * 8;
            result_.serial = (uint32_t)result_.data;
            result_.button = 0;
            result_.counter = 0;
            result_.crc = 0;
            result_.crcValid = false;
            result_.encrypted = false;
            result_.canEmulate = false;
            result_.type = "Urmet";
            found = true;
        }
        abortDecode();
        return found;
    }
};

PP_REGISTER_PROTOCOL(PPUrmet)
