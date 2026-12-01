#pragma once
/**
 * @file PPKeeloq.h
 * @brief Generic KeeLoq rolling-code decoder (the big one).
 *
 * PWM: te_short=400us, te_long=800us, te_delta=140us, 64-bit.
 * Frame = a few te_short HIGH pulses (header), then a ~te_short*10 gap, then
 * 64 PWM bits: bit 1 = te_short HIGH + te_long LOW, bit 0 = te_long HIGH +
 * te_short LOW; a gap >= te_short*2+te_delta ends the frame. The 64-bit word is
 * reverse-keyed to [fix:32][hop:32]; fix = [btn:4][serial:28], hop is the
 * encrypted part. Decode iterates the shared manufacturer keystore trying each
 * key's learning mode (simple / normal / magic-xor1 / magic-serial1-3), plus the
 * two unencrypted fixed variants AN-Motors and HCS101. A frame is accepted when
 * the decrypted button nibble matches fix's button AND the decrypted end-serial
 * byte matches fix's low byte (or is zero), recovering the 16-bit counter.
 *
 * Ported from Valkyrie keeloq.c (subghz_protocol_keeloq_check_remote_controller
 * + _selector) and keeloq_common.c. Learning schemes not present in
 * KeeloqCipher.h (SECURE, AERF, JCM, Erreka, Pujol, Stagnoli, Telcoma) are not
 * attempted; unknown-type keys fall back to the simple/mirrored/normal fan-out
 * exactly like PPStarLine's default path. Upstream TX is an external host
 * encode_plugin (enc_keeloq), so TX is NOT ported — decode-only.
 */

#include "PPProtocol.h"
#include "PPCommon.h"
#include "KeeloqCipher.h"
#include "PPKeystore.h"

class PPKeeloq : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "KeeLoq";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {400, 800, 140, 64};
        return t;
    }

    void reset() override { resetDecoder(); }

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
                DURATION_DIFF(duration, t.te_short * 10) < t.te_delta * 10) {
                parserStep_ = StepSaveDuration;
                decodeData_ = 0;
                decodeCountBit_ = 0;
            } else {
                parserStep_ = StepReset;
                headerCount_ = 0;
            }
            break;

        case StepSaveDuration:
            if (level) {
                teLast_ = duration;
                parserStep_ = StepCheckDuration;
            }
            break;

        case StepCheckDuration:
            if (!level) {
                if (duration >= (t.te_short * 2 + t.te_delta)) {
                    parserStep_ = StepReset;
                    bool found = false;
                    if ((decodeCountBit_ >= t.min_count_bit) &&
                        (decodeCountBit_ <= t.min_count_bit + 2)) {
                        if (lastData_ != decodeData_) {
                            lastData_ = decodeData_;
                            found = extractData();
                        }
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    headerCount_ = 0;
                    if (found) return true;
                } else if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                           (DURATION_DIFF(duration, t.te_long) < t.te_delta * 2)) {
                    if (decodeCountBit_ < t.min_count_bit) addBit(1);
                    else decodeCountBit_++;
                    parserStep_ = StepSaveDuration;
                } else if ((DURATION_DIFF(teLast_, t.te_long) < t.te_delta * 2) &&
                           (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    if (decodeCountBit_ < t.min_count_bit) addBit(0);
                    else decodeCountBit_++;
                    parserStep_ = StepSaveDuration;
                } else {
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
    uint64_t lastData_ = 0;

    enum {
        StepReset = 0,
        StepCheckPreambula,
        StepSaveDuration,
        StepCheckDuration,
    };

    // ---- decrypt acceptance (keeloq.c subghz_protocol_keeloq_check_decrypt) ----
    static bool checkDecrypt(uint32_t decrypt, uint8_t btn, uint16_t endSerial,
                             uint32_t& cnt) {
        if ((decrypt >> 28 == btn) &&
            ((((uint16_t)(decrypt >> 16)) & 0xFF) == endSerial ||
             (((uint16_t)(decrypt >> 16)) & 0xFF) == 0)) {
            cnt = decrypt & 0x0000FFFF;
            return true;
        }
        return false;
    }

    // Centurion variant: normal learning, fixed 10-bit serial 0x1CE.
    static bool checkDecryptCenturion(uint32_t decrypt, uint8_t btn, uint32_t& cnt) {
        if ((decrypt >> 28 == btn) && ((((uint16_t)(decrypt >> 16)) & 0x3FF) == 0x1CE)) {
            cnt = decrypt & 0x0000FFFF;
            return true;
        }
        return false;
    }

    static uint64_t byteMirror(uint64_t k) {
        uint64_t rev = 0;
        for (uint8_t j = 0; j < 64; j += 8)
            rev |= (uint64_t)((uint8_t)(k >> j)) << (56 - j);
        return rev;
    }

    // Returns true and fills mfName/cnt on first keystore key that decrypts.
    bool selector(uint32_t fix, uint32_t hop, uint8_t btn, uint16_t endSerial,
                  const char*& mfName, uint32_t& cnt) {
        for (size_t i = 0; i < pp::Keystore::count(); i++) {
            const pp::MfKey* mk = pp::Keystore::get(i);
            uint32_t d;

            switch (mk->learning) {
            case keeloq::LEARNING_SIMPLE:
                d = keeloq::decrypt(hop, mk->key);
                if (checkDecrypt(d, btn, endSerial, cnt)) { mfName = mk->name; return true; }
                break;

            case keeloq::LEARNING_NORMAL: {
                uint64_t man = keeloq::normalLearning(fix, mk->key);
                d = keeloq::decrypt(hop, man);
                if (std::strcmp(mk->name, "Centurion") == 0) {
                    if (checkDecryptCenturion(d, btn, cnt)) { mfName = mk->name; return true; }
                } else {
                    if (checkDecrypt(d, btn, endSerial, cnt)) { mfName = mk->name; return true; }
                }
                break;
            }

            case keeloq::LEARNING_MAGIC_XOR_TYPE_1: {
                uint64_t man = keeloq::magicXorType1(fix, mk->key);
                d = keeloq::decrypt(hop, man);
                if (checkDecrypt(d, btn, endSerial, cnt)) { mfName = mk->name; return true; }
                break;
            }

            case keeloq::LEARNING_MAGIC_SERIAL_TYPE_1: {
                uint64_t man = keeloq::magicSerialType1(fix, mk->key);
                d = keeloq::decrypt(hop, man);
                if (checkDecrypt(d, btn, endSerial, cnt)) { mfName = mk->name; return true; }
                break;
            }

            case keeloq::LEARNING_MAGIC_SERIAL_TYPE_2: {
                uint64_t man = keeloq::magicSerialType2(fix, mk->key);
                d = keeloq::decrypt(hop, man);
                if (checkDecrypt(d, btn, endSerial, cnt)) { mfName = mk->name; return true; }
                break;
            }

            case keeloq::LEARNING_MAGIC_SERIAL_TYPE_3: {
                uint64_t man = keeloq::magicSerialType3(fix, mk->key);
                d = keeloq::decrypt(hop, man);
                if (checkDecrypt(d, btn, endSerial, cnt)) { mfName = mk->name; return true; }
                break;
            }

            default: {  // LEARNING_UNKNOWN and any scheme not in KeeloqCipher.h
                uint64_t rev = byteMirror(mk->key);
                d = keeloq::decrypt(hop, mk->key);
                if (checkDecrypt(d, btn, endSerial, cnt)) { mfName = mk->name; return true; }
                d = keeloq::decrypt(hop, rev);
                if (checkDecrypt(d, btn, endSerial, cnt)) { mfName = mk->name; return true; }
                d = keeloq::decrypt(hop, keeloq::normalLearning(fix, mk->key));
                if (checkDecrypt(d, btn, endSerial, cnt)) { mfName = mk->name; return true; }
                d = keeloq::decrypt(hop, keeloq::normalLearning(fix, rev));
                if (checkDecrypt(d, btn, endSerial, cnt)) { mfName = mk->name; return true; }
                d = keeloq::decrypt(hop, keeloq::magicXorType1(fix, mk->key));
                if (checkDecrypt(d, btn, endSerial, cnt)) { mfName = mk->name; return true; }
                d = keeloq::decrypt(hop, keeloq::magicXorType1(fix, rev));
                if (checkDecrypt(d, btn, endSerial, cnt)) { mfName = mk->name; return true; }
                break;
            }
            }
        }
        return false;
    }

    bool extractData() {
        uint64_t key = pp_reverse64(decodeData_);
        uint32_t keyFix = (uint32_t)(key >> 32);
        uint32_t keyHop = (uint32_t)(key & 0xFFFFFFFF);

        uint32_t serial = keyFix & 0x0FFFFFFF;
        uint8_t btn = (uint8_t)(keyFix >> 28);
        uint16_t endSerial = (uint16_t)(keyFix & 0xFF);

        const char* mfName = "Unknown";
        uint32_t cnt = 0;

        // Unencrypted fixed variants recognised directly from the hop (keeloq.c).
        if (((keyHop >> 24) == ((keyHop >> 16) & 0x00FF)) &&
            ((keyFix >> 28) == ((keyHop >> 12) & 0x0F)) && ((keyHop & 0xFFF) == 0x404)) {
            mfName = "AN-Motors";
            cnt = keyHop >> 16;
        } else if (((keyHop & 0xFFF) == 0x000) &&
                   ((keyFix >> 28) == ((keyHop >> 12) & 0x0F))) {
            mfName = "HCS101";
            cnt = keyHop >> 16;
        } else {
            selector(keyFix, keyHop, btn, endSerial, mfName, cnt);
        }

        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = 64;
        result_.serial = serial;
        result_.button = btn;
        result_.counter = cnt;
        result_.encrypted = true;
        result_.canEmulate = false;
        result_.type = mfName;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPKeeloq)
