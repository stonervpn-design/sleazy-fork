#pragma once
/**
 * @file PPKinggatesStylo4k.h
 * @brief KingGates Stylo 4K rolling-code gate remote decoder (KeeLoq).
 *
 * PWM: te_short=400us, te_long=1100us, te_delta=140us, 89-bit frame.
 * Frame layout: a few te_short header pairs, a te_long*2 gap, a te_short*2
 * start bit, then 89 PWM bits. The first 53 bits are the fixed portion (fix),
 * the remaining 36 bits carry the KeeLoq hop (hop<<4, bit-reversed over 32).
 * The hop is KeeLoq-decrypted with a KingGates simple-learning manufacturer
 * key from the shared keystore; a frame validates when the decrypted button
 * nibble, the constant 0x0C nibble and the low serial byte all match the fix.
 * Upstream TX is an external encode_plugin (enc_kinggates_stylo_4k) that
 * re-encrypts via the keystore, so TX is NOT ported — decode-only.
 * Ported from Valkyrie kinggates_stylo_4k.c + keeloq_common (keeloq::decrypt).
 */

#include "PPProtocol.h"
#include "PPCommon.h"
#include "KeeloqCipher.h"
#include "PPKeystore.h"

class PPKinggatesStylo4k : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "KingGates Stylo 4k";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {400, 1100, 140, 89};
        return t;
    }

    void reset() override {
        resetDecoder();
        fix53_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();

        switch (parserStep_) {
        case StepReset:
            if (level && DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                parserStep_ = StepCheckPreambula;
                headerCount_++;
            }
            break;

        case StepCheckPreambula:
            if (!level && DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                parserStep_ = StepReset;
                break;
            }
            if ((headerCount_ > 2) &&
                DURATION_DIFF(duration, t.te_long * 2) < t.te_delta * 2) {
                parserStep_ = StepCheckStartBit;
            } else {
                parserStep_ = StepReset;
                headerCount_ = 0;
            }
            break;

        case StepCheckStartBit:
            if (level &&
                DURATION_DIFF(duration, t.te_short * 2) < t.te_delta * 2) {
                parserStep_ = StepSaveDuration;
                decodeData_ = 0;
                decodeCountBit_ = 0;
                fix53_ = 0;
                headerCount_ = 0;
            }
            break;

        case StepSaveDuration:
            if (!level) {
                if (duration >= (t.te_long * 3)) {
                    bool found = false;
                    if (decodeCountBit_ == t.min_count_bit) {
                        // data = 53-bit fix, data2 = 36-bit hop block
                        found = extractData(fix53_, decodeData_);
                    }
                    parserStep_ = StepReset;
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    fix53_ = 0;
                    headerCount_ = 0;
                    if (found) return true;
                } else {
                    teLast_ = duration;
                    parserStep_ = StepCheckDuration;
                }
            } else {
                parserStep_ = StepReset;
                headerCount_ = 0;
            }
            break;

        case StepCheckDuration:
            if (level) {
                if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_long) < t.te_delta * 2)) {
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else if ((DURATION_DIFF(teLast_, t.te_long) < t.te_delta * 2) &&
                           (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else {
                    parserStep_ = StepReset;
                    headerCount_ = 0;
                }
                if (decodeCountBit_ == 53) {
                    // Stash the fixed half, keep counting into the hop half.
                    fix53_ = decodeData_;
                    decodeData_ = 0;
                }
            } else {
                parserStep_ = StepReset;
                headerCount_ = 0;
            }
            break;
        }
        return false;
    }

private:
    uint64_t fix53_ = 0;

    enum {
        StepReset = 0,
        StepCheckPreambula,
        StepCheckStartBit,
        StepSaveDuration,
        StepCheckDuration,
    };

    /// Reverse the low `n` bits of `val` (mirrors subghz_protocol_blocks_reverse_key).
    static uint64_t revBits(uint64_t val, uint8_t n) {
        uint64_t out = 0;
        for (uint8_t i = 0; i < n; i++) {
            out |= ((val >> i) & 1ULL) << (n - 1 - i);
        }
        return out;
    }

    bool extractData(uint64_t rawFix, uint64_t rawHopBlock) {
        uint32_t hop = (uint32_t)revBits(rawHopBlock >> 4, 32);
        uint64_t fix = revBits(rawFix, 53);

        uint8_t btn = (uint8_t)((fix >> 17) & 0x0F);
        uint32_t serial = (uint32_t)(((fix >> 5) & 0xFFFF0000) | (fix & 0xFFFF));

        const char* mfName = "Unknown";
        uint32_t cnt = 0;
        bool found = matchKey(hop, btn, serial, mfName, cnt);

        result_.protocolName = PROTOCOL_NAME;
        result_.data = rawFix;
        result_.data2 = rawHopBlock;
        result_.dataBits = 89;
        result_.serial = serial;
        result_.button = btn;
        result_.counter = cnt;
        result_.encrypted = true;
        result_.canEmulate = false;
        result_.type = mfName;
        return true;
    }

    /// KingGates uses simple learning (manufacturer key == device key). We try
    /// every keystore key with the simple path, and — for keys of unknown type —
    /// the byte-mirrored and normal-learning fallbacks (as PPStarLine does).
    bool matchKey(uint32_t hop, uint8_t btn, uint32_t serial,
                  const char*& mfName, uint32_t& cnt) {
        for (size_t i = 0; i < pp::Keystore::count(); i++) {
            const pp::MfKey* mk = pp::Keystore::get(i);
            auto tryKey = [&](uint64_t dk) -> bool {
                uint32_t d = keeloq::decrypt(hop, dk);
                if (((d >> 28) == btn) && (((d >> 24) & 0x0F) == 0x0C) &&
                    (((d >> 16) & 0xFF) == (serial & 0xFF))) {
                    cnt = d & 0xFFFF;
                    mfName = mk->name;
                    return true;
                }
                return false;
            };
            uint64_t rev = 0;
            for (uint8_t j = 0; j < 64; j += 8)
                rev |= (uint64_t)((uint8_t)(mk->key >> j)) << (56 - j);

            switch (mk->learning) {
            case 1:  // SIMPLE
                if (tryKey(mk->key)) return true;
                break;
            case 2:  // NORMAL
                if (tryKey(keeloq::normalLearning((uint32_t)serial, mk->key))) return true;
                break;
            default:
                if (tryKey(mk->key)) return true;
                if (tryKey(rev)) return true;
                if (tryKey(keeloq::normalLearning((uint32_t)serial, mk->key))) return true;
                break;
            }
        }
        return false;
    }
};

PP_REGISTER_PROTOCOL(PPKinggatesStylo4k)
