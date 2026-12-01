#pragma once
/**
 * @file PPHitag2.h
 * @brief Hitag2 RKE (NXP PCF7946/7947) rolling-code remote decoder (decode only).
 *
 * Manchester (G.E. Thomas), per-burst te estimation (te≈90us Fiat/Alfa ..
 * te≈240us Ford Ka). OOK/AM, 433.92 MHz. 103-bit packet (USENIX 2016 Fig.11):
 *   [marker 16b=0x0001][UID 32b][btn 4b][lctr 10b][ks 32b][0 1b][chk 8b]
 *   - UID  : 32-bit identifier (constant per remote)
 *   - btn  : 4-bit button id
 *   - lctr : low 10 bits of the rolling counter (cleartext)
 *   - ks   : 32-bit Hitag2 keystream (the encrypted rolling part)
 *   - chk  : XOR-parity over the 10 bytes preceding it
 * Sync is self-validating via the checksum + 0x0001 marker in one polarity.
 *
 * DECODE ONLY: the rolling code is encrypted with a per-remote key, so there is
 * no roundtrip encoder (upstream encoder vtable is all-NULL). Key/counter
 * recovery needs the fast-correlation attack over >=4 traces (out of scope here);
 * this decoder exposes the raw UID/btn/lctr/ks exactly as upstream hitag2.c does.
 * Ported from Valkyrie hitag2.c.
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPHitag2 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Hitag2 RKE";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {240, 480, 120, HITAG2_DATA_BITS};
        return t;
    }

    void reset() override {
        resetDecoder();
        durCount_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        if (duration >= HITAG2_GAP) {
            bool found = processBurst();
            durCount_ = 0;
            return found;
        }
        if (duration < HITAG2_MIN_PULSE) {
            return false;  // ignore glitches without breaking the burst
        }
        if (durCount_ >= HITAG2_MAXDUR) {
            bool found = processBurst();
            durCount_ = 0;
            if (found) return true;
        }
        int32_t v = (int32_t)duration;
        if (v > 32000) v = 32000;
        durs_[durCount_++] = (int16_t)(level ? v : -v);
        return false;
    }

private:
    static constexpr int HITAG2_DATA_BITS    = 103;
    static constexpr int HITAG2_ALL_BITS_MAX = 400;
    static constexpr int HITAG2_MIN_BITS     = 88;
    static constexpr int HITAG2_MAXDUR       = 700;
    static constexpr uint32_t HITAG2_GAP     = 1500;
    static constexpr uint32_t HITAG2_MIN_PULSE = 30;
    static constexpr int HITAG2_TE_MIN       = 70;
    static constexpr int HITAG2_TE_MAX       = 320;

    int16_t  durs_[HITAG2_MAXDUR] = {};
    uint16_t durCount_ = 0;
    uint8_t  allBits_[(HITAG2_ALL_BITS_MAX + 7) / 8] = {};

    uint32_t uid_ = 0;
    uint8_t  btn_ = 0;
    uint16_t lctr_ = 0;
    uint32_t ks_ = 0;
    uint8_t  chk_ = 0;

    // ---- packed bit-buffer helpers (ported from blocks/bitbuf.h) ----
    static uint8_t bbGet(const uint8_t* buf, int i) {
        return (uint8_t)((buf[i >> 3] >> (i & 7)) & 1U);
    }
    static void bbSet(uint8_t* buf, int i, uint32_t v) {
        if (v & 1U) buf[i >> 3] |= (uint8_t)(1U << (i & 7));
        else        buf[i >> 3] &= (uint8_t)~(1U << (i & 7));
    }

    static uint32_t bitsToInt(const uint8_t* bits, int lo, int len) {
        uint32_t v = 0;
        for (int i = 0; i < len; i++) v = (v << 1) | (bbGet(bits, lo + i) & 1U);
        return v;
    }

    // Histogram-based te_short estimate over the plausible window.
    uint32_t estimateTe() const {
        const int bins = (HITAG2_TE_MAX - HITAG2_TE_MIN) / 10 + 1;
        uint16_t hist[(HITAG2_TE_MAX - HITAG2_TE_MIN) / 10 + 1];
        for (int i = 0; i < bins; i++) hist[i] = 0;
        for (int i = 0; i < durCount_; i++) {
            int d = durs_[i] < 0 ? -durs_[i] : durs_[i];
            if (d < HITAG2_TE_MIN || d > HITAG2_TE_MAX) continue;
            hist[(d - HITAG2_TE_MIN) / 10]++;
        }
        int best = 0;
        for (int i = 1; i < bins; i++)
            if (hist[i] > hist[best]) best = i;
        return (uint32_t)(HITAG2_TE_MIN + best * 10 + 5);
    }

    // Stateless G.E.-Thomas Manchester demod for a given polarity.
    int demod(uint32_t teShort, bool polarity, uint8_t* out) const {
        uint32_t teLong = 2 * teShort;
        uint32_t delta = teShort * 45 / 100;
        if (delta < 40) delta = 40;
        int n = 0;
        bool half = false;
        for (int i = 0; i < durCount_ && n < HITAG2_ALL_BITS_MAX - 1; i++) {
            bool level = durs_[i] > 0;
            uint32_t d = durs_[i] < 0 ? (uint32_t)(-durs_[i]) : (uint32_t)durs_[i];
            bool isLong = DURATION_DIFF(d, teLong) <= delta;
            bool isShort = DURATION_DIFF(d, teShort) <= delta;
            uint8_t bl = polarity ? (level ? 1 : 0) : (level ? 0 : 1);
            if (isLong) {
                bbSet(out, n++, bl);
                half = false;
            } else if (isShort) {
                if (half) {
                    bbSet(out, n++, bl);
                    half = false;
                } else {
                    half = true;
                }
            } else {
                half = false;  // noise/invalid: drop, keep scanning
            }
        }
        return n;
    }

    // Checksum-validated sync + field extraction (ported from find_and_emit).
    bool findAndEmit(int n) {
        const uint8_t* b = allBits_;
        if (n < HITAG2_MIN_BITS) return false;

        for (int cs = 0; cs + 88 <= n; cs++) {
            // (1) require the fixed '0' bit between ks and chk.
            if (bbGet(b, cs + 79) != 0) continue;
            // (2) verify the 16-bit marker word = 0x0001 ending at cs.
            if (cs < 15) continue;
            uint16_t marker = (uint16_t)bitsToInt(b, cs - 15, 16);
            if (marker != 0x0001) continue;
            // (3) XOR-parity checksum over the 10 bytes preceding chk.
            uint8_t x = 0;
            for (int i = cs; i < cs + 80; i += 8) {
                x ^= (uint8_t)bitsToInt(b, i, 8);
            }
            uint8_t chk = (uint8_t)bitsToInt(b, cs + 80, 8);
            if (x != chk) continue;
            // (4) reject the all-zero / all-one UID.
            uint32_t uid = bitsToInt(b, cs + 1, 32);
            if (uid == 0 || uid == 0xFFFFFFFF) continue;

            uint8_t  btn = (uint8_t)bitsToInt(b, cs + 33, 4);
            uint16_t lctr = (uint16_t)bitsToInt(b, cs + 37, 10);
            uint32_t ks = bitsToInt(b, cs + 47, 32);

            // (5) counter/keystream plausibility bound.
            if ((lctr == 0 && ks == 0) ||
                (lctr == 0x3FF && ks == 0xFFFFFFFF)) {
                continue;
            }

            uid_ = uid;
            btn_ = btn;
            lctr_ = lctr;
            ks_ = ks;
            chk_ = chk;

            // generic.data = UID:32 | btn:4 | lctr:10 | ks_hi:18 (low 14b of ks
            // do not fit in 64 bits, so the full keystream is exposed in data2).
            uint64_t data = ((uint64_t)uid_ << 32) |
                            ((uint64_t)(btn_ & 0xF) << 28) |
                            ((uint64_t)(lctr_ & 0x3FF) << 18) |
                            (uint64_t)(ks_ >> 14);

            result_.protocolName = PROTOCOL_NAME;
            result_.data = data;
            result_.data2 = (uint64_t)ks_;   // full 32-bit keystream
            result_.dataBits = HITAG2_DATA_BITS;
            result_.serial = uid_;
            result_.button = btn_;
            result_.counter = lctr_;
            result_.crc = chk_;
            result_.crcValid = true;         // checksum already matched
            result_.encrypted = true;
            result_.canEmulate = false;
            result_.type = "Hitag2 RKE";
            return true;
        }
        return false;
    }

    bool processBurst() {
        if (durCount_ < HITAG2_MIN_BITS) return false;
        uint32_t te = estimateTe();
        for (int pol = 0; pol < 2; pol++) {
            int n = demod(te, pol != 0, allBits_);
            if (findAndEmit(n)) return true;
        }
        return false;
    }
};

PP_REGISTER_PROTOCOL(PPHitag2)
