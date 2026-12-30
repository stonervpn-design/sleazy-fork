#pragma once
/**
 * @file PPJarolift.h
 * @brief Jarolift (TDC) rolling-shutter rolling-code decoder.
 *
 * PWM: te_short=400us, te_long=800us, te_delta=167us, 72-bit.
 * Header = 8 te_short HIGH pulses then a ~te_long*5 LOW gap, then 72 PWM bits:
 * bit 1 = te_short HIGH + te_long LOW, bit 0 = te_long HIGH + te_short LOW; the
 * frame ends on a >= te_long*3 LOW gap. The first 64 bits form the key word
 * ([btn:4][serial:28][hop:32]); the trailing 8 bits are the group byte.
 * Decode reverse-keys the word, then for each keystore key derives the device
 * key via KeeLoq normal learning on the 28-bit serial, decrypts the hop and
 * accepts when the decrypted serial-echo byte matches the fix serial low byte,
 * recovering button, counter and the 16-bit disc/seed.
 *
 * Upstream keys this to KEELOQ_LEARNING_NORMAL_JAROLIFT entries; pp::Keystore
 * has no such tag, so every key is tried with normal learning (the acceptance
 * check gates false positives). Upstream TX is an external host encode_plugin
 * (enc_jarolift), so TX is NOT ported. Ported from Valkyrie jarolift.c.
 */

#include "PPProtocol.h"
#include "PPCommon.h"
#include "KeeloqCipher.h"
#include "PPKeystore.h"

class PPJarolift : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Jarolift";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {400, 800, 167, 72};
        return t;
    }

    void reset() override {
        resetDecoder();
        word_ = 0;
        group8_ = 0;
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
            if (!level && (headerCount_ == 8) &&
                DURATION_DIFF(duration, t.te_long * 5) < t.te_delta * 6) {
                parserStep_ = StepSaveDuration;
                decodeData_ = 0;
                decodeCountBit_ = 0;
                headerCount_ = 0;
            } else {
                parserStep_ = StepReset;
                headerCount_ = 0;
            }
            break;

        case StepSaveDuration:
            if (level) {
                teLast_ = duration;
                parserStep_ = StepCheckDuration;
            } else {
                headerCount_ = 0;
                parserStep_ = StepReset;
            }
            break;

        case StepCheckDuration:
            if (!level) {
                if (decodeCountBit_ == 64) {
                    word_ = decodeData_;
                    decodeData_ = 0;
                }
                if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_long) < t.te_delta)) {
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else if ((DURATION_DIFF(teLast_, t.te_long) < t.te_delta) &&
                           (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else {
                    if (duration >= (t.te_long * 3)) {
                        if (DURATION_DIFF(teLast_, t.te_long) < t.te_delta) {
                            addBit(0);
                        } else if (DURATION_DIFF(teLast_, t.te_short) < t.te_delta) {
                            addBit(1);
                        }
                        bool found = false;
                        if (decodeCountBit_ == t.min_count_bit) {
                            group8_ = decodeData_;
                            found = extractData();
                        }
                        parserStep_ = StepReset;
                        decodeData_ = 0;
                        decodeCountBit_ = 0;
                        headerCount_ = 0;
                        if (found) return true;
                        break;
                    }
                    parserStep_ = StepReset;
                    headerCount_ = 0;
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
    uint64_t word_ = 0;    // first 64 bits
    uint64_t group8_ = 0;  // trailing 8-bit group byte

    enum {
        StepReset = 0,
        StepCheckPreambula,
        StepSaveDuration,
        StepCheckDuration,
    };

    bool extractData() {
        uint32_t group = (uint32_t)pp_reverse8((uint8_t)(group8_ & 0xFF));
        uint64_t key = pp_reverse64(word_);
        uint32_t serial = (uint32_t)((key >> 32) & 0xFFFFFFF);
        uint32_t hop = (uint32_t)(key & 0xFFFFFFFF);

        bool ret = false;
        uint32_t decrypt = 0;
        const char* mfName = "Unknown";
        for (size_t i = 0; i < pp::Keystore::count(); i++) {
            const pp::MfKey* mk = pp::Keystore::get(i);
            uint64_t man = keeloq::normalLearning(serial, mk->key);
            uint32_t d = keeloq::decrypt(hop, man);
            if (((d >> 16) & 0xFF) == (serial & 0xFF)) {
                decrypt = d;
                mfName = mk->name;
                ret = true;
                break;
            }
        }

        uint8_t btn = 0;
        uint32_t cnt = 0, seed = 0;
        if (ret) {
            btn = (uint8_t)((key >> 60) & 0xF);
            seed = ((decrypt >> 24) << 8) | group;  // group is an 8-bit byte; >>8 was always 0
            cnt = decrypt & 0xFFFF;
        } else {
            serial = 0;
        }

        result_.protocolName = PROTOCOL_NAME;
        result_.data = word_;
        result_.data2 = group8_;
        result_.dataBits = 72;
        result_.serial = serial;
        result_.button = btn;
        result_.counter = cnt;
        result_.bsMagic = seed;
        result_.encrypted = true;
        result_.canEmulate = false;
        result_.type = mfName;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPJarolift)
