#pragma once
/**
 * @file PPCameAtomo.h
 * @brief CAME Atomo rolling-code gate remote decoder.
 *
 * Manchester: te_short=600us, te_long=1200us, te_delta=250us, 62-bit frame.
 * After a long idle gap the 62 Manchester bits are decoded (inverted bit sense,
 * matching upstream `decode_data = (decode_data << 1) | !data`). The 62-bit word
 * is inverted (XOR all-ones) and shifted left 4, then run through the self-
 * contained "Atomo" stream cipher (atomoDecrypt) to recover a 64-bit packet:
 *   [cnt2:8][cnt:16][serial:32][btn-nibble:...]. Serial/counter/button come
 * straight out of that packet; no keystore is involved.
 * Upstream TX is an external Manchester encode_plugin (enc_came_atomo), so TX is
 * NOT ported — decode-only. Ported from Valkyrie came_atomo.c + the Flipper
 * manchester_decoder transition table (inlined per spec).
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPCameAtomo : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "CAME Atomo";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {600, 1200, 250, 62};
        return t;
    }

    void reset() override {
        resetDecoder();
        manchesterState_ = MMid1;
    }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        uint8_t event = MReset;

        switch (parserStep_) {
        case StepReset:
            if ((!level) &&
                ((DURATION_DIFF(duration, t.te_long * 10) < t.te_delta * 20) ||
                 (DURATION_DIFF(duration, t.te_long * 60) < t.te_delta * 40))) {
                parserStep_ = StepDecoderData;
                decodeData_ = 0;
                decodeCountBit_ = 1;
                uint8_t ns;
                manchesterAdvance(manchesterState_, MReset, &ns, nullptr);
                manchesterState_ = ns;
                manchesterAdvance(manchesterState_, MShortLow, &ns, nullptr);
                manchesterState_ = ns;
            }
            break;

        case StepDecoderData:
            if (!level) {
                if (DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                    event = MShortLow;
                } else if (DURATION_DIFF(duration, t.te_long) < t.te_delta) {
                    event = MLongLow;
                } else if (duration >= (t.te_long * 2 + t.te_delta)) {
                    bool found = false;
                    if (decodeCountBit_ == t.min_count_bit) {
                        found = extractData();
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 1;
                    uint8_t ns;
                    manchesterAdvance(manchesterState_, MReset, &ns, nullptr);
                    manchesterState_ = ns;
                    manchesterAdvance(manchesterState_, MShortLow, &ns, nullptr);
                    manchesterState_ = ns;
                    if (found) return true;
                } else {
                    parserStep_ = StepReset;
                }
            } else {
                if (DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                    event = MShortHigh;
                } else if (DURATION_DIFF(duration, t.te_long) < t.te_delta) {
                    event = MLongHigh;
                } else {
                    parserStep_ = StepReset;
                }
            }

            if (event != MReset) {
                bool data = false;
                uint8_t ns;
                bool ok = manchesterAdvance(manchesterState_, event, &ns, &data);
                manchesterState_ = ns;
                if (ok) {
                    decodeData_ = (decodeData_ << 1) | (uint64_t)(!data);
                    decodeCountBit_++;
                }
            }
            break;
        }
        return false;
    }

private:
    uint8_t manchesterState_ = 1;  // MMid1

    enum {
        StepReset = 0,
        StepDecoderData,
    };

    // --- Flipper manchester_decoder transition table (inlined) ---
    enum MEvent : uint8_t {
        MShortLow = 0, MShortHigh = 2, MLongLow = 4, MLongHigh = 6, MReset = 8
    };
    enum MState : uint8_t {
        MStart1 = 0, MMid1 = 1, MMid0 = 2, MStart0 = 3
    };

    static bool manchesterAdvance(uint8_t state, uint8_t event,
                                  uint8_t* nextState, bool* data) {
        static const uint8_t transitions[4] = {
            0b00000001, 0b10010001, 0b10011011, 0b11111011};
        bool result = false;
        uint8_t ns;
        if (event == MReset) {
            ns = MMid1;
        } else {
            ns = (transitions[state] >> event) & 0x3;
            if (ns == state) {
                ns = MMid1;
            } else if (ns == MMid0) {
                if (data) *data = false;
                result = true;
            } else if (ns == MMid1) {
                if (data) *data = true;
                result = true;
            }
        }
        *nextState = ns;
        return result;
    }

    // --- Self-contained Atomo stream cipher (from came_atomo.c) ---
    static void atomoDecrypt(uint8_t* buff) {
        buff[0] = (uint8_t)((buff[0] ^ 5) & 0x7F);
        uint8_t tmpB = (uint8_t)((-buff[0]) & 0x7F);

        uint8_t bitCnt = 8;
        while (bitCnt < 59) {
            if ((tmpB & 0x18) && (((tmpB / 8) & 3) != 3)) {
                tmpB = (uint8_t)(((tmpB << 1) & 0xFF) | 1);
            } else {
                tmpB = (uint8_t)((tmpB << 1) & 0xFF);
            }
            if (tmpB & 0x80) {
                buff[bitCnt / 8] ^= (uint8_t)(0x80 >> (bitCnt & 7));
            }
            bitCnt++;
        }
    }

    bool extractData() {
        uint64_t d = decodeData_;
        d ^= 0xFFFFFFFFFFFFFFFFULL;
        d <<= 4;

        uint8_t pack[8];
        pack[0] = (uint8_t)(d >> 56);
        pack[1] = (uint8_t)((d >> 48) & 0xFF);
        pack[2] = (uint8_t)((d >> 40) & 0xFF);
        pack[3] = (uint8_t)((d >> 32) & 0xFF);
        pack[4] = (uint8_t)((d >> 24) & 0xFF);
        pack[5] = (uint8_t)((d >> 16) & 0xFF);
        pack[6] = (uint8_t)((d >> 8) & 0xFF);
        pack[7] = (uint8_t)(d & 0xFF);

        atomoDecrypt(pack);

        uint16_t cnt2 = pack[0];
        uint16_t cnt = (uint16_t)((uint16_t)pack[1] << 8 | pack[2]);
        uint32_t serial = (uint32_t)pack[3] << 24 | (uint32_t)pack[4] << 16 |
                          (uint32_t)pack[5] << 8 | (uint32_t)pack[6];

        uint8_t btn = 0;
        uint8_t btnDecode = (uint8_t)(pack[7] >> 4);
        if (btnDecode == 0x0) btn = 0x1;
        else if (btnDecode == 0x2) btn = 0x2;
        else if (btnDecode == 0x4) btn = 0x3;
        else if (btnDecode == 0x6) btn = 0x4;

        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = 62;
        result_.serial = serial;
        result_.button = btn;
        result_.counter = cnt;
        result_.crc = (uint8_t)cnt2;  // Atomo prefix byte (0x7e nominal)
        result_.encrypted = true;
        result_.canEmulate = false;
        result_.type = PROTOCOL_NAME;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPCameAtomo)
