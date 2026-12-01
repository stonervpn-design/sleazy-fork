#pragma once
/**
 * @file PPFaacSlh.h
 * @brief FAAC SLH / SLH2 (and Genius) rolling-code decoder.
 *
 * PWM: te_short=255us, te_long=595us, te_delta=100us, 64-bit.
 * Preamble = a te_long*2 HIGH + te_long*2 LOW pair, then 64 PWM bits:
 * bit 0 = te_short HIGH + te_long LOW, bit 1 = te_long HIGH + te_short LOW; a
 * HIGH >= te_short*3+te_delta ends a block. The 64-bit word is [fix:32][hop:32]
 * with fix = [serial:28][btn:4]. A programming frame (hop byte0==0x00,
 * fix byte3==0x52, fix byte2==0x0F) is detected and its seed recovered by the
 * shift/XOR unwind. Otherwise the counter is recovered by FAAC learning
 * (KeeLoq-encrypt of seed and of (seed>>16)<<16|0x544D to form the device key)
 * then KeeLoq-decrypt of the hop; the low 20 bits are the counter.
 *
 * Upstream selects the type-5 manufacturer key by name (FAAC_SLH default, or the
 * one the .sub names, e.g. Genius). This port looks the key up by name in
 * pp::Keystore. Without a programming frame the seed is 0 (as upstream starts
 * it), so the recovered counter is only meaningful once a seed is known — the
 * serial/button are always recovered from the fix word. Upstream TX is an
 * external host encode_plugin (enc_faac_slh), so TX is NOT ported.
 * Ported from Valkyrie faac_slh.c + keeloq_common faac_learning.
 */

#include "PPProtocol.h"
#include "PPCommon.h"
#include "KeeloqCipher.h"
#include "PPKeystore.h"

class PPFaacSlh : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "FAAC SLH";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {255, 595, 100, 64};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();

        switch (parserStep_) {
        case StepReset:
            if (level && DURATION_DIFF(duration, t.te_long * 2) < t.te_delta * 3) {
                parserStep_ = StepFoundPreambula;
            }
            break;

        case StepFoundPreambula:
            if (!level && DURATION_DIFF(duration, t.te_long * 2) < t.te_delta * 3) {
                parserStep_ = StepSaveDuration;
                decodeData_ = 0;
                decodeCountBit_ = 0;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepSaveDuration:
            if (level) {
                if (duration >= (t.te_short * 3 + t.te_delta)) {
                    parserStep_ = StepFoundPreambula;
                    bool found = false;
                    if (decodeCountBit_ == t.min_count_bit) {
                        found = extractData();
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    if (found) return true;
                } else {
                    teLast_ = duration;
                    parserStep_ = StepCheckDuration;
                }
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepCheckDuration:
            if (!level) {
                if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_long) < t.te_delta)) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if ((DURATION_DIFF(teLast_, t.te_long) < t.te_delta) &&
                           (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else {
                    parserStep_ = StepReset;
                }
            } else {
                parserStep_ = StepReset;
            }
            break;
        }
        return false;
    }

private:
    enum {
        StepReset = 0,
        StepFoundPreambula,
        StepSaveDuration,
        StepCheckDuration,
    };

    // FAAC learning: build the device key from the seed (keeloq_common_faac_learning).
    static uint64_t faacLearning(uint32_t seed, uint64_t key) {
        uint16_t hs = (uint16_t)(seed >> 16);
        const uint16_t ending = 0x544D;
        uint32_t lsb = (uint32_t)hs << 16 | ending;
        return (uint64_t)keeloq::encrypt(seed, key) << 32 | keeloq::encrypt(lsb, key);
    }

    // Find the type-5 FAAC key by name (FAAC_SLH default, else any FAAC/Genius).
    static bool findFaacKey(uint64_t& out, const char*& name) {
        const pp::MfKey* fallback = nullptr;
        for (size_t i = 0; i < pp::Keystore::count(); i++) {
            const pp::MfKey* mk = pp::Keystore::get(i);
            if (std::strcmp(mk->name, "FAAC_SLH") == 0) { out = mk->key; name = mk->name; return true; }
            if (!fallback && (std::strstr(mk->name, "FAAC") || std::strstr(mk->name, "Genius")))
                fallback = mk;
        }
        if (fallback) { out = fallback->key; name = fallback->name; return true; }
        return false;
    }

    bool extractData() {
        uint32_t codeFix = (uint32_t)(decodeData_ >> 32);
        uint32_t codeHop = (uint32_t)(decodeData_ & 0xFFFFFFFF);

        uint8_t dp[8];
        dp[0] = (uint8_t)(codeHop & 0xFF);
        dp[1] = (uint8_t)((codeHop >> 8) & 0xFF);
        dp[2] = (uint8_t)((codeHop >> 16) & 0xFF);
        dp[3] = (uint8_t)(codeHop >> 24);
        dp[4] = (uint8_t)(codeFix & 0xFF);
        dp[5] = (uint8_t)((codeFix >> 8) & 0xFF);
        dp[6] = (uint8_t)((codeFix >> 16) & 0xFF);
        dp[7] = (uint8_t)(codeFix >> 24);

        uint32_t serial = 0, cnt = 0, seed = 0;
        uint8_t btn = 0;
        bool prog = false;

        if ((dp[7] == 0x52) && (dp[6] == 0x0F) && (dp[0] == 0x00)) {
            // Programming frame: unwind the seed.
            prog = true;
            uint8_t tmp;
            for (uint8_t i = dp[1] & 0xF; i != 0; i--) {
                tmp = dp[2];
                dp[2] = dp[2] >> 1 | (dp[3] & 1) << 7;
                dp[3] = dp[3] >> 1 | (dp[4] & 1) << 7;
                dp[4] = dp[4] >> 1 | (dp[5] & 1) << 7;
                dp[5] = dp[5] >> 1 | (tmp & 1) << 7;
            }
            dp[2] ^= dp[1];
            dp[3] ^= dp[1];
            dp[4] ^= dp[1];
            dp[5] ^= dp[1];
            seed = (uint32_t)dp[5] << 24 | dp[4] << 16 | dp[3] << 8 | dp[2];
            cnt = dp[1];
        } else {
            if (codeFix != 0) {
                serial = codeFix >> 4;
                btn = codeFix & 0xF;
            }
            uint64_t key = 0;
            const char* name = nullptr;
            if (findFaacKey(key, name)) {
                uint64_t man = faacLearning(seed, key);
                uint32_t decrypt = keeloq::decrypt(codeHop, man);
                cnt = decrypt & 0xFFFFF;
            }
        }

        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = 64;
        result_.serial = serial;
        result_.button = btn;
        result_.counter = cnt;
        result_.encrypted = true;
        result_.canEmulate = false;
        result_.type = prog ? "FAAC SLH (prog)" : "FAAC SLH";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPFaacSlh)
