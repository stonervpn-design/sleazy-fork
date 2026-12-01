#pragma once
/**
 * @file PPSecplusV2.h
 * @brief Chamberlain/LiftMaster Security+ 2.0 decoder (decode-only).
 *
 * Manchester-encoded: te_short=250us, te_long=500us, te_delta=110us, 62-bit per
 * packet. A long (~te_long*130) blank gap primes the decoder, then 62 Manchester
 * bits are recovered. Each frame carries a header (0x3C...) and a packet-type bit.
 * Packet 1 is latched (stored in data2); when packet 2 arrives after packet 1 and
 * the header/packet masks validate, the pair is emitted (data = packet 2,
 * data2 = packet 1). The fixed/rolling split requires the inverse of
 * encode_half (mix_order/invert un-shuffle), which upstream performs only in its
 * get_string plugin — not ported here, so raw packets are reported. Upstream TX is
 * an external encode_plugin (enc_secplus_v2) with rolling-counter logic, so TX is
 * NOT ported — decode-only. Ported from Valkyrie secplus_v2.c + manchester_decoder.c.
 */

#include "PPProtocol.h"

class PPSecplusV2 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Security+ 2.0";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {250, 500, 110, 62};
        return t;
    }

    void reset() override {
        resetDecoder();
        manchesterState_ = MANCHESTER_RESET_STATE;
        packet1_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        int event = MEvReset;

        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_long * 130) < t.te_delta * 100)) {
                parserStep_ = StepDecoderData;
                decodeData_ = 0;
                decodeCountBit_ = 0;
                packet1_ = 0;
                primeManchester();
            }
            break;

        case StepDecoderData:
            if (!level) {
                if (DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                    event = MEvShortLow;
                } else if (DURATION_DIFF(duration, t.te_long) < t.te_delta) {
                    event = MEvLongLow;
                } else if (duration >= (t.te_long * 2UL + t.te_delta)) {
                    bool found = false;
                    if (decodeCountBit_ == t.min_count_bit) {
                        if (checkPacket()) {
                            found = extractData();
                            parserStep_ = StepReset;
                        }
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    primeManchester();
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
                    decodeData_ = (decodeData_ << 1) | (uint64_t)data;
                    decodeCountBit_++;
                }
            }
            break;
        }
        return false;
    }

private:
    static constexpr uint64_t HEADER      = 0x3C0000000000ULL;
    static constexpr uint64_t HEADER_MASK = 0xFFFF3C0000000000ULL;
    static constexpr uint64_t PACKET_1    = 0x000000000000ULL;
    static constexpr uint64_t PACKET_2    = 0x010000000000ULL;
    static constexpr uint64_t PACKET_MASK = 0x30000000000ULL;

    uint64_t packet1_ = 0;

    enum {
        StepReset = 0,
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

    // Upstream primes with Reset, LongHigh, ShortLow after the header gap.
    void primeManchester() {
        manchesterState_ = MANCHESTER_RESET_STATE;
        bool tmp = false;
        manchesterAdvance(MEvLongHigh, tmp);
        manchesterAdvance(MEvShortLow, tmp);
    }

    // Latch packet 1; signal "found" when packet 2 arrives with packet 1 held.
    bool checkPacket() {
        if ((decodeData_ & HEADER_MASK) == HEADER) {
            if ((decodeData_ & PACKET_MASK) == PACKET_1) {
                packet1_ = decodeData_;
            } else if (((decodeData_ & PACKET_MASK) == PACKET_2) && packet1_) {
                return true;
            }
        }
        return false;
    }

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_; // packet 2
        result_.data2 = packet1_;   // packet 1
        result_.dataBits = 62;
        result_.encrypted = true;
        result_.canEmulate = false;
        result_.type = PROTOCOL_NAME;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPSecplusV2)
