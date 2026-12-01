#pragma once
/**
 * @file PPPorscheCayenne.h
 * @brief Porsche Cayenne key fob protocol decoder (64-bit rolling code).
 *
 * PWM, te_short=1680µs, te_long=3370µs, OOK. Long sync run (>=15 x 3370µs),
 * 5930µs gap, then 64 PWM bits: (short LOW, long HIGH)=0, (long LOW, short HIGH)=1.
 * Payload is an 8-byte frame whose rolling fields are derived from a 24-bit
 * rotate+XOR engine keyed by a per-press counter. The counter is recovered by
 * brute force (1..256) against the ported compute_frame (porsche_cayenne.c),
 * which also serves as decode validation. Decode-only: the TX wire framing lives
 * in an external encoder plugin, so generatePulseData is not implemented.
 * Ported from Valkyrie porsche_cayenne.c.
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPPorscheCayenne : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Porsche Cayenne";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {TE_SHORT, TE_LONG, TE_DELTA, 64};
        return t;
    }

    void reset() override {
        resetDecoder();
        parserStep_ = StepReset;
        syncCount_ = 0;
        rawData_ = 0;
        bitCount_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        const uint32_t teS = TE_SHORT;
        const uint32_t teL = TE_LONG;
        const uint32_t teD = TE_DELTA;

        switch (parserStep_) {
        case StepReset:
            if (!level && DURATION_DIFF(duration, PC_TE_SYNC) < teD) {
                syncCount_ = 1;
                parserStep_ = StepSync;
            }
            break;

        case StepSync:
            if (level) {
                if (DURATION_DIFF(duration, PC_TE_SYNC) < teD) {
                    // stay
                } else if (syncCount_ >= PC_SYNC_MIN &&
                           DURATION_DIFF(duration, PC_TE_GAP) < teD) {
                    parserStep_ = StepGapLow;
                } else {
                    parserStep_ = StepReset;
                }
            } else {
                if (DURATION_DIFF(duration, PC_TE_SYNC) < teD) {
                    syncCount_++;
                } else if (syncCount_ >= PC_SYNC_MIN &&
                           DURATION_DIFF(duration, PC_TE_GAP) < teD) {
                    parserStep_ = StepGapHigh;
                } else {
                    parserStep_ = StepReset;
                }
            }
            break;

        case StepGapHigh:
            if (level && DURATION_DIFF(duration, PC_TE_GAP) < teD) {
                rawData_ = 0;
                bitCount_ = 0;
                parserStep_ = StepData;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepGapLow:
            if (!level && DURATION_DIFF(duration, PC_TE_GAP) < teD) {
                rawData_ = 0;
                bitCount_ = 0;
                parserStep_ = StepData;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepData:
            if (level) {
                bool bit;
                if (DURATION_DIFF(teLast_, teS) < teD && DURATION_DIFF(duration, teL) < teD) {
                    bit = false;
                } else if (DURATION_DIFF(teLast_, teL) < teD &&
                           DURATION_DIFF(duration, teS) < teD) {
                    bit = true;
                } else {
                    parserStep_ = StepReset;
                    break;
                }
                rawData_ = (rawData_ << 1) | (bit ? 1u : 0u);
                bitCount_++;

                if (bitCount_ == 64) {
                    bool got = finish();
                    parserStep_ = StepReset;
                    return got;
                }
            } else {
                teLast_ = duration;
            }
            break;
        }
        return false;
    }

private:
    static constexpr uint32_t TE_SHORT = 1680;
    static constexpr uint32_t TE_LONG = 3370;
    static constexpr uint32_t TE_DELTA = 500;
    static constexpr uint32_t PC_TE_SYNC = 3370u;
    static constexpr uint32_t PC_TE_GAP = 5930u;
    static constexpr int PC_SYNC_MIN = 15;

    enum {
        StepReset = 0,
        StepSync,
        StepGapHigh,
        StepGapLow,
        StepData,
    };

    uint16_t syncCount_ = 0;
    uint64_t rawData_ = 0;
    uint8_t bitCount_ = 0;

    // Faithful port of porsche_cayenne_compute_frame: rebuilds pkt[0..7] from
    // serial + button + counter + frame_type via a 24-bit rotate + XOR engine.
    static void computeFrame(uint32_t serial24, uint8_t btn, uint16_t counter,
                             uint8_t frameType, uint8_t* pkt) {
        uint8_t b0 = (uint8_t)((btn << 4) | (frameType & 0x07));
        uint8_t b1 = (serial24 >> 16) & 0xFF;
        uint8_t b2 = (serial24 >> 8) & 0xFF;
        uint8_t b3 = serial24 & 0xFF;

        uint16_t cnt = counter + 1;
        uint8_t cntLo = cnt & 0xFF;
        uint8_t cntHi = (cnt >> 8) & 0xFF;

        uint8_t rH = b3;
        uint8_t rM = b1;
        uint8_t rL = b2;

        auto rotate24 = [&]() {
            uint8_t ch = (uint8_t)((rH >> 7) & 1u);
            uint8_t cm = (uint8_t)((rM >> 7) & 1u);
            uint8_t cl = (uint8_t)((rL >> 7) & 1u);
            rH = (uint8_t)((rH << 1) | cm);
            rM = (uint8_t)((rM << 1) | cl);
            rL = (uint8_t)((rL << 1) | ch);
        };

        for (int i = 0; i < 4; i++) rotate24();
        for (int j = 0; j < cntLo; j++) rotate24();

        uint8_t a9A = rH ^ b0;

        uint8_t nb9B_p1 = (uint8_t)((~cntLo << 2) & 0xFC) ^ rM; nb9B_p1 &= 0xCC;
        uint8_t nb9B_p2 = (uint8_t)((~cntHi << 2) & 0xFC) ^ rM; nb9B_p2 &= 0x30;
        uint8_t nb9B_p3 = (uint8_t)((~cntHi >> 6) & 0x03) ^ rM; nb9B_p3 &= 0x03;
        uint8_t a9B = nb9B_p1 | nb9B_p2 | nb9B_p3;

        uint8_t nb9C_p1 = (uint8_t)((~cntLo >> 2) & 0x3F) ^ rL; nb9C_p1 &= 0x33;
        uint8_t nb9C_p2 = (uint8_t)((~cntHi & 0x03) << 6) ^ rL; nb9C_p2 &= 0xC0;
        uint8_t nb9C_p3 = (uint8_t)((~cntHi >> 2) & 0x3F) ^ rL; nb9C_p3 &= 0x0C;
        uint8_t a9C = nb9C_p1 | nb9C_p2 | nb9C_p3;

        pkt[0] = b0;
        pkt[1] = b1;
        pkt[2] = b2;
        pkt[3] = b3;
        pkt[4] = (uint8_t)(((a9A >> 2) & 0x3F) | ((~cntLo & 0x03u) << 6));
        pkt[5] = (uint8_t)((~cntLo & 0xC0u) | ((a9A & 0x03u) << 4) | (a9B & 0x0Cu) |
                           ((~cntLo >> 2) & 0x03u));
        pkt[6] = (uint8_t)(((a9B & 0x03u) << 6) | ((a9C >> 2) & 0x3Cu) |
                           ((~cntLo >> 4) & 0x03u));
        pkt[7] = (uint8_t)(((a9B >> 4) & 0x0Fu) | ((a9C & 0x0Fu) << 4));
    }

    bool finish() {
        uint8_t pkt[8];
        uint64_t raw = rawData_;
        for (int i = 7; i >= 0; i--) {
            pkt[i] = raw & 0xFF;
            raw >>= 8;
        }

        uint32_t serial = ((uint32_t)pkt[1] << 16) | ((uint32_t)pkt[2] << 8) | pkt[3];
        uint8_t btn = pkt[0] >> 4;
        uint8_t ft = pkt[0] & 0x07;

        uint16_t matched = 0;
        uint8_t tryPkt[8];
        for (uint16_t tryCnt = 1; tryCnt <= 256; tryCnt++) {
            computeFrame(serial, btn, (uint16_t)(tryCnt - 1), ft, tryPkt);
            if (tryPkt[4] == pkt[4] && tryPkt[5] == pkt[5] && tryPkt[6] == pkt[6] &&
                tryPkt[7] == pkt[7]) {
                matched = tryCnt;
                break;
            }
        }

        // Gate on brute-force match: no match -> false positive, no report.
        if (matched == 0) return false;

        result_.data = rawData_;
        result_.dataBits = 64;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = serial;
        result_.button = btn;
        result_.counter = matched;
        result_.crcValid = true;
        result_.encrypted = true;
        result_.canEmulate = false;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPPorscheCayenne)
