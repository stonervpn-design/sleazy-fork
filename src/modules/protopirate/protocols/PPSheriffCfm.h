#pragma once
/**
 * @file PPSheriffCfm.h
 * @brief Sheriff CFM (ZX-750 / ZX-930) rolling-code alarm fob decoder (decode-only).
 *
 * PWM: te_short=400us, te_long=800us, te_delta=140us, 64-bit.
 * Header = a few te_short pulses then a ~te_short*10 gap, then 64 PWM bits:
 *   bit 1 = short HIGH + long LOW,  bit 0 = long HIGH + short LOW; frame ends on a
 *   gap >= te_short*2+te_delta. The 64-bit word is [fix:32][hop:32]; the hop half
 *   is run through a model-specific byte transform then KeeLoq-decrypted with an
 *   embedded manufacturer key (stored XOR-obfuscated with a PI byte table, decoded
 *   at runtime). A frame is accepted when the decrypted button byte is one of
 *   {0x10,0x20,0x40,0x80} AND the decrypted serial low-10 bits match the fixed
 *   half; the model that validates selects ZX-750 vs ZX-930.
 * Upstream TX is an external encode_plugin (enc_sheriff_cfm) that re-encrypts via
 * KeeLoq (not present in this .c), so TX is NOT ported — decode-only. Ported from
 * Valkyrie sheriff_cfm.c + keeloq_common (keeloq::decrypt).
 */

#include "PPProtocol.h"
#include "KeeloqCipher.h"

class PPSheriffCfm : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Sheriff CFM";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {400, 800, 140, 64};
        return t;
    }

    void reset() override {
        resetDecoder();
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
            if ((!level) && (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                parserStep_ = StepReset;
                break;
            }
            if ((headerCount_ > 2) &&
                (DURATION_DIFF(duration, t.te_short * 10) < t.te_delta * 10)) {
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
                    bool found = false;
                    if ((decodeCountBit_ >= t.min_count_bit) &&
                        (decodeCountBit_ <= t.min_count_bit + 2)) {
                        if (tryDecrypt(decodeData_)) {
                            found = extractData();
                        }
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    headerCount_ = 0;
                    parserStep_ = StepReset;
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
    enum {
        StepReset = 0,
        StepCheckPreambula,
        StepSaveDuration,
        StepCheckDuration,
    };

    enum Model : uint8_t {
        ModelZX750 = 0,
        ModelZX930 = 1,
        ModelCount = 2,
    };

    uint8_t model_ = 0;

    // --- Embedded manufacturer keys, XOR-obfuscated with a PI byte table ---
    static const uint8_t* piBytes() {
        static const uint8_t v[16] = {
            0xA4, 0x58, 0xFE, 0xA3, 0xF4, 0x93, 0x3D, 0x7E,
            0x0D, 0x95, 0x74, 0x8F, 0x72, 0x8E, 0xB6, 0x58,
        };
        return v;
    }
    static const uint8_t* zx750Encoded() {
        static const uint8_t v[8] = {0x32, 0x4D, 0xCB, 0x84, 0x5F, 0xE9, 0x27, 0xCB};
        return v;
    }
    static const uint8_t* zx930Encoded() {
        static const uint8_t v[8] = {0x94, 0x3B, 0x63, 0xA5, 0xE8, 0xF3, 0xAB, 0x60};
        return v;
    }

    static void piDecode(uint8_t* out, const uint8_t* enc, size_t piOffset, size_t len) {
        for (size_t i = 0; i < len; i++) out[i] = enc[i] ^ piBytes()[piOffset + i];
    }

    static uint8_t rlf(uint8_t in) { return (uint8_t)((in << 1) | (in >> 7)); }
    static uint8_t rrf(uint8_t in) { return (uint8_t)((in >> 1) | (in << 7)); }
    static uint8_t swap(uint8_t in) { return (uint8_t)((in << 4) | (in >> 4)); }

    static void decryptTransform(uint8_t* hop, uint8_t model) {
        uint8_t temp;
        switch (model) {
        case ModelZX750:
            hop[0] = swap(hop[0]);
            hop[2] = swap(hop[2]);
            break;
        case ModelZX930:
            hop[0] = ~hop[0];
            temp = hop[1];
            hop[1] = hop[2];
            hop[2] = temp;
            hop[0] = rrf(hop[0]);
            hop[1] = swap(hop[1]);
            hop[1] = rlf(hop[1]);
            hop[1] = rlf(hop[1]);
            break;
        default:
            break;
        }
    }

    static uint64_t getMfKey(uint8_t model) {
        uint8_t dkey[8];
        switch (model) {
        case ModelZX750: piDecode(dkey, zx750Encoded(), 0, 8); break;
        case ModelZX930: piDecode(dkey, zx930Encoded(), 8, 8); break;
        default: return 0;
        }
        uint64_t key = 0;
        for (int i = 7; i >= 0; i--) key = (key << 8) | dkey[i];
        return key;
    }

    bool tryDecrypt(uint64_t data) {
        uint32_t hopEncrypted = (uint32_t)(data & 0xFFFFFFFF);
        uint32_t fix = (uint32_t)(data >> 32);

        for (uint8_t model = 0; model < ModelCount; model++) {
            uint8_t hopBytes[4];
            hopBytes[0] = (uint8_t)(hopEncrypted & 0xFF);
            hopBytes[1] = (uint8_t)((hopEncrypted >> 8) & 0xFF);
            hopBytes[2] = (uint8_t)((hopEncrypted >> 16) & 0xFF);
            hopBytes[3] = (uint8_t)((hopEncrypted >> 24) & 0xFF);

            decryptTransform(hopBytes, model);

            uint32_t hopTransformed = (uint32_t)hopBytes[0] |
                                      ((uint32_t)hopBytes[1] << 8) |
                                      ((uint32_t)hopBytes[2] << 16) |
                                      ((uint32_t)hopBytes[3] << 24);

            uint64_t mfkey = getMfKey(model);
            uint32_t decrypted = keeloq::decrypt(hopTransformed, mfkey);

            uint16_t decSerialLo = (uint16_t)((decrypted >> 16) & 0x3FF);
            uint16_t fixSerialLo = (uint16_t)(fix & 0x3FF);
            uint8_t btnByte = (uint8_t)((decrypted >> 24) & 0xFF);
            bool validBtn = (btnByte == 0x10 || btnByte == 0x20 ||
                             btnByte == 0x40 || btnByte == 0x80);

            if (validBtn && (decSerialLo == fixSerialLo)) {
                model_ = model;
                decBtn_ = btnByte;
                decSerial_ = fix;
                decCnt_ = (uint16_t)(decrypted & 0xFFFF);
                return true;
            }
        }
        return false;
    }

    uint8_t decBtn_ = 0;
    uint32_t decSerial_ = 0;
    uint16_t decCnt_ = 0;

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = 64;
        result_.serial = decSerial_;
        result_.button = decBtn_;
        result_.counter = decCnt_;
        result_.encrypted = true;
        result_.crcValid = true;
        result_.canEmulate = false;
        result_.keyIndex = model_;
        result_.type = (model_ == ModelZX750) ? "Sheriff ZX-750" : "Sheriff ZX-930";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPSheriffCfm)
