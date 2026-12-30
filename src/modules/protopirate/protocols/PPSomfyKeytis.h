#pragma once
/**
 * @file PPSomfyKeytis.h
 * @brief Somfy Keytis rolling-code remote decoder (decode-only).
 *
 * Manchester-encoded: te_short=640us, te_long=1280us, te_delta=250us, 80-bit.
 * Same preamble/Manchester scheme as Somfy Telis but 80 data bits: the first 56
 * bits are the obfuscated command frame (data ^= data>>8, 4-bit XOR checksum),
 * the trailing 24 bits are the press-duration counter (stored in data2). A frame
 * is emitted only when the 56-bit frame's checksum validates.
 * Upstream TX is an external encode_plugin (enc_somfy_keytis) with rolling
 * counter + custom-button logic (not in this .c), so TX is NOT ported this pass
 * — decode-only. Ported from Valkyrie somfy_keytis.c + manchester_decoder.c.
 */

#include "PPProtocol.h"

class PPSomfyKeytis : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Somfy Keytis";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {640, 1280, 250, 80};
        return t;
    }

    void reset() override {
        resetDecoder();
        manchesterState_ = MANCHESTER_RESET_STATE;
        pressDurationCounter_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        int event = MEvReset;

        switch (parserStep_) {
        case StepReset:
            if (level && DURATION_DIFF(duration, t.te_short * 4) < t.te_delta * 4) {
                parserStep_ = StepFoundPreambula;
                headerCount_++;
            }
            break;

        case StepFoundPreambula:
            if (!level && DURATION_DIFF(duration, t.te_short * 4) < t.te_delta * 4) {
                parserStep_ = StepCheckPreambula;
            } else {
                headerCount_ = 0;
                parserStep_ = StepReset;
            }
            break;

        case StepCheckPreambula:
            if (level) {
                if (DURATION_DIFF(duration, t.te_short * 4) < t.te_delta * 4) {
                    parserStep_ = StepFoundPreambula;
                    headerCount_++;
                } else if ((headerCount_ > 1) &&
                           (DURATION_DIFF(duration, t.te_short * 7) < t.te_delta * 4)) {
                    parserStep_ = StepDecoderData;
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    pressDurationCounter_ = 0;
                    manchesterState_ = MANCHESTER_RESET_STATE;
                    bool tmp = false;
                    manchesterAdvance(MEvLongHigh, tmp);
                }
            }
            break;

        case StepDecoderData:
            if (!level) {
                if (DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                    event = MEvShortLow;
                } else if (DURATION_DIFF(duration, t.te_long) < t.te_delta) {
                    event = MEvLongLow;
                } else if (duration >= (t.te_long + t.te_delta)) {
                    bool found = false;
                    if (decodeCountBit_ == t.min_count_bit) {
                        uint64_t dataTmp = decodeData_ ^ (decodeData_ >> 8);
                        if (((dataTmp >> 40) & 0xF) == somfyCrc(dataTmp)) {
                            found = extractData();
                        }
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    manchesterState_ = MANCHESTER_RESET_STATE;
                    bool tmp = false;
                    manchesterAdvance(MEvLongHigh, tmp);
                    parserStep_ = StepReset;
                    if (found) return true;
                } else {
                    parserStep_ = StepReset;
                }
            } else {
                if (DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                    event = MEvShortHigh;
                } else if (DURATION_DIFF(duration, t.te_long) < t.te_delta) {
                    event = MEvLongHigh;
                } else {
                    parserStep_ = StepReset;
                }
            }

            if (event != MEvReset) {
                bool data = false;
                if (manchesterAdvance(event, data)) {
                    if (decodeCountBit_ < 56) {
                        decodeData_ = (decodeData_ << 1) | (uint64_t)data;
                    } else {
                        pressDurationCounter_ =
                            (pressDurationCounter_ << 1) | (uint32_t)data;
                    }
                    decodeCountBit_++;
                }
            }
            break;
        }
        return false;
    }

private:
    uint32_t pressDurationCounter_ = 0;

    enum {
        StepReset = 0,
        StepFoundPreambula,
        StepCheckPreambula,
        StepDecoderData,
    };

    // Manchester state machine (ported from toolbox/manchester_decoder.c)
    enum {
        MEvShortLow = 0,
        MEvShortHigh = 2,
        MEvLongLow = 4,
        MEvLongHigh = 6,
        MEvReset = 8,
    };
    enum {
        MStateStart1 = 0,
        MStateMid1 = 1,
        MStateMid0 = 2,
        MStateStart0 = 3,
    };
    static constexpr int MANCHESTER_RESET_STATE = MStateMid1;
    int manchesterState_ = MANCHESTER_RESET_STATE;

    bool manchesterAdvance(int event, bool& data) {
        static const uint8_t transitions[] = {0b00000001, 0b10010001, 0b10011011, 0b11111011};
        bool result = false;
        int newState;
        if (event == MEvReset) {
            newState = MANCHESTER_RESET_STATE;
        } else {
            newState = (transitions[manchesterState_] >> event) & 0x3;
            if (newState == manchesterState_) {
                newState = MANCHESTER_RESET_STATE;
            } else if (newState == MStateMid0) {
                data = false;
                result = true;
            } else if (newState == MStateMid1) {
                data = true;
                result = true;
            }
        }
        manchesterState_ = newState;
        return result;
    }

    static uint8_t somfyCrc(uint64_t data) {
        uint8_t crc = 0;
        data &= 0xFFF0FFFFFFFFFFULL;
        for (uint8_t i = 0; i < 56; i += 8) {
            crc = crc ^ (uint8_t)(data >> i) ^ (uint8_t)(data >> (i + 4));
        }
        return crc & 0xF;
    }

    bool extractData() {
        uint64_t dataTmp = decodeData_ ^ (decodeData_ >> 8);
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;            // 56-bit command frame
        result_.data2 = pressDurationCounter_; // trailing 24-bit press-duration
        result_.dataBits = 80;
        result_.button = (uint8_t)((dataTmp >> 44) & 0xF);  // RTS control = high nibble of byte1 (bits 44-47), matches Telis + checksum at >>40
        result_.counter = (uint32_t)((dataTmp >> 24) & 0xFFFF);
        result_.serial = (uint32_t)(dataTmp & 0xFFFFFF);
        result_.crc = (uint8_t)((dataTmp >> 40) & 0xF);
        result_.crcValid = true;
        result_.encrypted = true;
        result_.canEmulate = false;
        result_.type = PROTOCOL_NAME;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPSomfyKeytis)
