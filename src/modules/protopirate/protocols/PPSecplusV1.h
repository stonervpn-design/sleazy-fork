#pragma once
/**
 * @file PPSecplusV1.h
 * @brief Chamberlain/LiftMaster Security+ 1.0 decoder (decode-only).
 *
 * Ternary (base-3) symbol encoding: te_short=500us, te_long=1500us,
 * te_delta=100us, 21 trits per packet, 2 packets (42 trits / 84 symbols total).
 * Each packet starts with a long (~te_short*120) blank gap, then a start symbol
 * (te_short => packet 1 base index 0, te_long => packet 2 base index 21). Trits
 * are recovered from (te_last,duration) ratios (1:3 => 0, 2:2 => 1, 3:1 => 2) and
 * stored in data_array[]. When both packets are seen the base-3 digits are folded
 * into a 32-bit fixed code and 32-bit rolling code (per upstream secplus_v1_decode).
 * data = (fixed<<32)|reverse32(rolling). Upstream TX is an external encode_plugin
 * (enc_secplus_v1) that rebuilds the full ternary stream (not present in this .c),
 * so TX is NOT ported — decode-only. Ported from Valkyrie secplus_v1.c.
 */

#include "PPProtocol.h"

class PPSecplusV1 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Security+ 1.0";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {500, 1500, 100, 21};
        return t;
    }

    void reset() override {
        resetDecoder();
        packetAccepted_ = 0;
        basePacketIndex_ = 0;
        memset(dataArray_, 0, sizeof(dataArray_));
    }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();

        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_short * 120) < t.te_delta * 120)) {
                parserStep_ = StepSearchStartBit;
                decodeData_ = 0;
                decodeCountBit_ = 0;
                packetAccepted_ = 0;
                memset(dataArray_, 0, sizeof(dataArray_));
            }
            break;

        case StepSearchStartBit:
            if (level) {
                if (DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                    basePacketIndex_ = PACKET_1_INDEX_BASE;
                    dataArray_[decodeCountBit_ + basePacketIndex_] = BIT_0;
                    decodeCountBit_++;
                    parserStep_ = StepSaveDuration;
                } else if (DURATION_DIFF(duration, t.te_long) < t.te_delta) {
                    basePacketIndex_ = PACKET_2_INDEX_BASE;
                    dataArray_[decodeCountBit_ + basePacketIndex_] = BIT_2;
                    decodeCountBit_++;
                    parserStep_ = StepSaveDuration;
                } else {
                    parserStep_ = StepReset;
                }
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepSaveDuration:
            if (!level) {
                if (DURATION_DIFF(duration, t.te_short * 120) < t.te_delta * 120) {
                    bool found = false;
                    if (decodeCountBit_ == t.min_count_bit) {
                        if (basePacketIndex_ == PACKET_1_INDEX_BASE)
                            packetAccepted_ |= PACKET_1_ACCEPTED;
                        if (basePacketIndex_ == PACKET_2_INDEX_BASE)
                            packetAccepted_ |= PACKET_2_ACCEPTED;

                        if (packetAccepted_ == (PACKET_1_ACCEPTED | PACKET_2_ACCEPTED)) {
                            decodeFrame();
                            found = extractData();
                            parserStep_ = StepReset;
                        }
                    }
                    if (!found) {
                        parserStep_ = StepSearchStartBit;
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    if (found) return true;
                } else {
                    teLast_ = duration;
                    parserStep_ = StepDecoderData;
                }
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepDecoderData:
            if (level && (decodeCountBit_ <= t.min_count_bit)) {
                if ((DURATION_DIFF(teLast_, t.te_short * 3) < t.te_delta * 3) &&
                    (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    dataArray_[decodeCountBit_ + basePacketIndex_] = BIT_0;
                    decodeCountBit_++;
                    parserStep_ = StepSaveDuration;
                } else if ((DURATION_DIFF(teLast_, t.te_short * 2) < t.te_delta * 2) &&
                           (DURATION_DIFF(duration, t.te_short * 2) < t.te_delta * 2)) {
                    dataArray_[decodeCountBit_ + basePacketIndex_] = BIT_1;
                    decodeCountBit_++;
                    parserStep_ = StepSaveDuration;
                } else if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                           (DURATION_DIFF(duration, t.te_short * 3) < t.te_delta * 3)) {
                    dataArray_[decodeCountBit_ + basePacketIndex_] = BIT_2;
                    decodeCountBit_++;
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
    static constexpr int8_t BIT_0 = 0;
    static constexpr int8_t BIT_1 = 1;
    static constexpr int8_t BIT_2 = 2;
    static constexpr uint8_t PACKET_1_INDEX_BASE = 0;
    static constexpr uint8_t PACKET_2_INDEX_BASE = 21;
    static constexpr uint8_t PACKET_1_ACCEPTED = (1 << 0);
    static constexpr uint8_t PACKET_2_ACCEPTED = (1 << 1);

    uint8_t dataArray_[44] = {0};
    uint8_t packetAccepted_ = 0;
    uint8_t basePacketIndex_ = 0;
    uint32_t fixed_ = 0;
    uint32_t rolling_ = 0;

    enum {
        StepReset = 0,
        StepSearchStartBit,
        StepSaveDuration,
        StepDecoderData,
    };

    // Fold the base-3 digit pairs into fixed/rolling codes (secplus_v1_decode).
    void decodeFrame() {
        uint32_t rolling = 0;
        uint32_t fixed = 0;
        uint32_t acc = 0;
        uint8_t digit = 0;

        for (uint8_t i = 1; i < 21; i += 2) {
            digit = dataArray_[i];
            rolling = (rolling * 3) + digit;
            acc += digit;

            digit = (60 + dataArray_[i + 1] - acc) % 3;
            fixed = (fixed * 3) + digit;
            acc += digit;
        }

        acc = 0;

        for (uint8_t i = 22; i < 42; i += 2) {
            digit = dataArray_[i];
            rolling = (rolling * 3) + digit;
            acc += digit;

            digit = (60 + dataArray_[i + 1] - acc) % 3;
            fixed = (fixed * 3) + digit;
            acc += digit;
        }

        fixed_ = fixed;
        rolling_ = pp_reverse32(rolling);
    }

    static bool checkFixed(uint32_t fixed) {
        uint8_t id1 = (fixed / 9) % 3;
        uint8_t btn = fixed % 3;
        if (id1 == 0) return false;
        if (!(btn == 0 || btn == 1 || btn == 2)) return false;
        return true;
    }

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = ((uint64_t)fixed_ << 32) | rolling_;
        result_.dataBits = 42; // 2 * min_count_bit
        result_.serial = fixed_;
        result_.button = (uint8_t)(fixed_ % 3);
        result_.counter = rolling_;
        result_.crcValid = checkFixed(fixed_);
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.type = PROTOCOL_NAME;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPSecplusV1)
