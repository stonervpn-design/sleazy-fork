#pragma once
/**
 * @file PPBmw.h
 * @brief BMW key fob decoder/encoder (rolling code).
 *
 * OOK/AM. Chip time Te=62µs (1T=40..90µs, 2T=100..160µs). Each logical bit is
 * a Manchester chip pair: rising (0,1)=1, falling (1,0)=0. A long "true"
 * preamble precedes a 16-bit sync word (0x599E, or its inverse 0xA661 → data
 * inverted), then 128 payload bits (64 hi + 64 lo).
 * Layout (hi): [sync:16][serial:32][btn_byte:8][fixed=0x89:8].
 *         (lo): [cnt_hi:16][cnt_lo1:1][hop:47].
 * The 47-bit hop is encrypted (kept verbatim); fixed fields validate the frame.
 * TX = faithful port of the inline upstream encoder (replay of hi+lo).
 * Ported from Valkyrie bmw.c
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPBmw : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "BMW";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {TE_US, TE_US * 2, 25, 128};
        return t;
    }

    void reset() override {
        resetDecoder();
        resetSoft();
    }

    bool feed(bool level, uint32_t duration) override {
        frameFound_ = false;

        if (duration >= GAP_US) {
            finishGap(level);
            return frameFound_;
        }

        const uint8_t n = chips(duration);
        if (n == 0) { resetSoft(); return false; }

        switch (parserStep_) {
        case StepReset:
            if (level && n == 2) {
                parserStep_ = StepAgc;
            } else if (level && n == 1) {
                preambleCount_ = 0;
                parserStep_ = StepPreambleLow;
            } else if (!level && n == 1) {
                preambleCount_ = 0;
                parserStep_ = StepPreambleHigh;
            }
            break;

        case StepAgc:
            if (!level && (n == 1 || n == 2)) {
                parserStep_ = StepWaitPreambleHigh;
            } else if (level && n == 1) {
                preambleCount_ = 0;
                parserStep_ = StepPreambleLow;
            } else {
                resetSoft();
            }
            break;

        case StepWaitPreambleHigh:
            if (level && n == 1) {
                preambleCount_ = 0;
                parserStep_ = StepPreambleLow;
            } else if (level && n == 2) {
                parserStep_ = StepAgc;
            } else if (!level && (n == 1 || n == 2)) {
                // stay
            } else {
                resetSoft();
            }
            break;

        case StepPreambleLow:
            if (!level && n == 1) {
                preambleCount_++;
                if (preambleCount_ > PREAMBLE_MAX) { resetSoft(); break; }
                parserStep_ = StepPreambleHigh;
            } else if (!level && n == 2 && preambleCount_ >= PREAMBLE_MIN) {
                enterHeader(false);
            } else {
                resetSoft();
            }
            break;

        case StepPreambleHigh:
            if (level && n == 1) {
                parserStep_ = StepPreambleLow;
            } else if (level && n == 2 && preambleCount_ >= PREAMBLE_MIN) {
                enterHeader(true);
            } else {
                resetSoft();
            }
            break;

        case StepHeader:
        case StepData:
            for (uint8_t i = 0; i < n; i++) {
                if (parserStep_ != StepHeader && parserStep_ != StepData) break;
                addChip(level);
            }
            break;

        default:
            resetSoft();
            break;
        }

        return frameFound_;
    }

    // Faithful port of the inline upstream encoder: 212 "true" preamble bits,
    // 64 hi bits, 64 lo bits (MSB-first), trailing repeat gap. Consecutive
    // same-level chips are merged, matching bmw_emit_merge.
    std::vector<PPPulse> generatePulseData(const PPDecodeResult& r) override {
        std::vector<PPPulse> out;
        auto emitBit = [&](bool bitValue) {
            if (bitValue) { push(out, false, TE_US); push(out, true, TE_US); }
            else          { push(out, true, TE_US);  push(out, false, TE_US); }
        };
        for (uint16_t n = 0; n < PREAMBLE_BITS; n++) emitBit(true);
        for (int8_t b = 63; b >= 0; b--) emitBit((r.data >> b) & 1);
        for (int8_t b = 63; b >= 0; b--) emitBit((r.data2 >> b) & 1);
        push(out, false, REPEAT_GAP_US);
        return out;
    }

private:
    static constexpr uint32_t TE_US         = 62;
    static constexpr uint32_t TE1_MIN       = 40;
    static constexpr uint32_t TE1_MAX       = 90;
    static constexpr uint32_t TE2_MIN       = 100;
    static constexpr uint32_t TE2_MAX       = 160;
    static constexpr uint32_t GAP_US        = 400;
    static constexpr uint16_t PREAMBLE_MIN  = 32;
    static constexpr uint16_t PREAMBLE_MAX  = 280;
    static constexpr uint16_t PREAMBLE_BITS = 212;
    static constexpr uint16_t SYNC          = 0x599E;
    static constexpr uint16_t SYNC_INV      = 0xA661;
    static constexpr uint16_t HEADER_HUNT_MAX = 40;
    static constexpr uint8_t  FIXED_VALUE   = 0x89;
    static constexpr uint32_t CNT_MASK      = 0x1FFFF;
    static constexpr uint64_t HOP_MASK      = 0x7FFFFFFFFFFFULL;
    static constexpr uint8_t  BTN_TEMPLATE  = 0x01;
    static constexpr uint8_t  BTN_TEMPLATE_MASK = 0xE7;
    static constexpr uint8_t  BTN_XX_MASK   = 0x3;
    static constexpr uint32_t REPEAT_GAP_US = 200000;

    enum {
        StepReset = 0,
        StepAgc,
        StepWaitPreambleHigh,
        StepPreambleLow,
        StepPreambleHigh,
        StepHeader,
        StepData,
    };

    uint64_t decodeHead_    = 0;   // hi 64 bits
    uint16_t preambleCount_ = 0;
    uint16_t headerBits_    = 0;
    uint16_t syncReg_       = 0;
    int8_t   pairChip_      = -1;
    bool     invert_        = false;
    bool     frameFound_    = false;

    static bool is1t(uint32_t d) { return d >= TE1_MIN && d <= TE1_MAX; }
    static bool is2t(uint32_t d) { return d >= TE2_MIN && d <= TE2_MAX; }
    static uint8_t chips(uint32_t d) { return is1t(d) ? 1 : (is2t(d) ? 2 : 0); }

    static void push(std::vector<PPPulse>& v, bool level, uint32_t us) {
        int32_t val = level ? (int32_t)us : -(int32_t)us;
        if (!v.empty() && ((v.back().duration > 0) == level))
            v.back().duration += val;
        else
            v.push_back({val});
    }

    static uint8_t wireXx(uint8_t btnByte) { return (btnByte >> 3) & BTN_XX_MASK; }
    static uint32_t wireCnt(uint64_t lo) {
        return (uint32_t)((((lo >> 48) & 0xFFFFU) << 1) | ((lo >> 47) & 1U));
    }

    static const char* btnName(uint8_t btn) {
        switch (btn) {
        case 0x1: return "Unlock";
        case 0x2: return "Lock";
        case 0x3: return "Trunk";
        default:  return "?";
        }
    }

    void resetSoft() {
        parserStep_ = StepReset;
        decodeData_ = 0;
        decodeCountBit_ = 0;
        decodeHead_ = 0;
        preambleCount_ = 0;
        headerBits_ = 0;
        syncReg_ = 0;
        pairChip_ = -1;
        invert_ = false;
    }

    // 128-bit shift register (port of subghz_protocol_blocks_add_to_128_bit).
    void add128(uint8_t bit) {
        if (++decodeCountBit_ > 64) {
            decodeHead_ = (decodeHead_ << 1) | (decodeData_ >> 63);
        }
        decodeData_ = (decodeData_ << 1) | bit;
    }

    bool fieldsValid(uint64_t hi) const {
        uint16_t sync = (uint16_t)(hi >> 48);
        uint8_t btnByte = (uint8_t)((hi >> 8) & 0xFF);
        uint8_t fixed = (uint8_t)(hi & 0xFF);
        if (sync != SYNC) return false;
        if ((btnByte & BTN_TEMPLATE_MASK) != BTN_TEMPLATE) return false;
        if (wireXx(btnByte) == 0) return false;
        if (fixed != FIXED_VALUE) return false;
        return true;
    }

    void parseFields(uint64_t hi, uint64_t lo) {
        uint8_t btnByte = (uint8_t)((hi >> 8) & 0xFF);
        result_.data = hi;
        result_.data2 = lo;
        result_.dataBits = 128;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = (uint32_t)(hi >> 16);
        result_.button = wireXx(btnByte);
        result_.counter = wireCnt(lo) & CNT_MASK;
        result_.crc = FIXED_VALUE;
        result_.crcValid = true;
        result_.type = btnName(result_.button);
        result_.encrypted = true;    // 47-bit hop
        result_.canEmulate = true;
    }

    void tryCallback() {
        if (decodeCountBit_ != 128) return;
        uint64_t hi = decodeHead_;
        uint64_t lo = decodeData_;
        if (!fieldsValid(hi)) { resetSoft(); return; }
        parseFields(hi, lo);
        frameFound_ = true;
        resetSoft();
    }

    void seedPayloadSync() {
        decodeData_ = 0;
        decodeCountBit_ = 0;
        decodeHead_ = 0;
        for (int8_t i = 15; i >= 0; i--) add128((SYNC >> i) & 1);
    }

    void addLogicalBit(bool bit) {
        switch (parserStep_) {
        case StepHeader:
            syncReg_ = (uint16_t)((syncReg_ << 1) | (bit ? 1U : 0U));
            headerBits_++;
            if (syncReg_ == SYNC) {
                invert_ = false;
                seedPayloadSync();
                parserStep_ = StepData;
            } else if (syncReg_ == SYNC_INV) {
                invert_ = true;
                seedPayloadSync();
                parserStep_ = StepData;
            } else if (headerBits_ >= HEADER_HUNT_MAX) {
                resetSoft();
            }
            break;
        case StepData: {
            bool value = invert_ ? !bit : bit;
            if (decodeCountBit_ >= 128) { tryCallback(); return; }
            add128(value ? 1 : 0);
            if (decodeCountBit_ == 128) tryCallback();
            break;
        }
        default:
            resetSoft();
            break;
        }
    }

    void addChip(bool chip) {
        if (pairChip_ < 0) { pairChip_ = chip ? 1 : 0; return; }
        uint8_t first = (uint8_t)pairChip_;
        uint8_t second = chip ? 1 : 0;
        pairChip_ = -1;
        if (first == 0 && second == 1) addLogicalBit(true);
        else if (first == 1 && second == 0) addLogicalBit(false);
        else resetSoft();
    }

    void enterHeader(bool level) {
        parserStep_ = StepHeader;
        headerBits_ = 0;
        syncReg_ = 0;
        invert_ = false;
        decodeData_ = 0;
        decodeCountBit_ = 0;
        decodeHead_ = 0;
        pairChip_ = level ? 1 : 0;
    }

    void finishGap(bool level) {
        if (parserStep_ == StepHeader || parserStep_ == StepData) {
            if (pairChip_ == 0 && level) addLogicalBit(true);
            else if (pairChip_ == 1 && !level) addLogicalBit(false);
            pairChip_ = -1;
            tryCallback();
        }
        resetSoft();
    }
};

PP_REGISTER_PROTOCOL(PPBmw)
