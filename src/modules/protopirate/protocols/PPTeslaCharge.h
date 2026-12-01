#pragma once
/**
 * @file PPTeslaCharge.h
 * @brief Tesla charge-port opener (fixed code) decoder/encoder.
 *
 * Biphase / Manchester, te=400us (te_delta=140, ~35%), 50-bit payload.
 * Fixed, non-rolling code shared by every car: 0x00036B5564C725E6.
 *   US: 315.00 MHz, EU/AUS: 433.92 MHz, OOK/AM.
 * Decode validates the full 50-bit constant; encoder re-synthesises the burst
 * with the same biphase rule, so a capture can be replayed.
 * Ported from Valkyrie tesla_charge.c (decode) + enc_tesla_charge.c (TX).
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPTeslaCharge : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Tesla Charge Port";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {400, 800, 140, 50};
        return t;
    }

    void reset() override {
        resetDecoder();
        manchState_ = Mid1;
    }

    bool feed(bool level, uint32_t duration) override {
        ManchesterEvent event = classify(level, duration);

        if (event == EventReset) {
            // End of a burst (or noise). Accept only the exact 50-bit constant.
            bool found = false;
            if (decodeCountBit_ == TESLA_MIN_BITS && decodeData_ == TESLA_FIX_CODE) {
                found = extractData();
            }
            decodeData_ = 0;
            decodeCountBit_ = 0;
            manchState_ = Mid1;
            return found;
        }

        bool bit = false;
        if (manchAdvance(event, &bit)) {
            decodeData_ = (decodeData_ << 1) | (bit ? 1ULL : 0ULL);
            decodeCountBit_++;
            if (decodeCountBit_ > 64) {
                decodeData_ = 0;
                decodeCountBit_ = 0;
            }
        }
        return false;
    }

    // Re-synthesise the biphase burst (ported from enc_tesla_charge.c).
    std::vector<PPPulse> generatePulseData(const PPDecodeResult& r) override {
        std::vector<PPPulse> pulses;
        const int32_t te = 400;
        uint64_t data = r.data ? r.data : TESLA_FIX_CODE;
        uint16_t bits = r.dataBits ? r.dataBits : (uint16_t)TESLA_MIN_BITS;

        // Preamble: 12 short high/low cells + a trailing short high.
        for (uint8_t i = 0; i < 12; i++) {
            pulses.push_back({ te});
            pulses.push_back({-te});
        }
        pulses.push_back({te});
        // Sync gap: ~3*te low.
        pulses.push_back({-te * 3});

        // Payload: biphase, MSB first.
        //   first  half-bit level = !prev_second (transition every bit boundary)
        //   second half-bit level = !bit
        // Entering payload the line is low, so prev_second = 0.
        uint8_t prevSecond = 0;
        for (uint16_t i = bits; i > 0; i--) {
            uint8_t b = (uint8_t)((data >> (i - 1)) & 1ULL);
            bool first = (prevSecond == 0);
            bool second = (b == 0);
            if (first == second) {
                pulses.push_back({first ? te * 2 : -(te * 2)});
            } else {
                pulses.push_back({first ? te : -te});
                pulses.push_back({second ? te : -te});
            }
            prevSecond = second ? 1 : 0;
        }
        // Inter-burst gap before the next repeat.
        pulses.push_back({-te * 3});
        return pulses;
    }

private:
    static constexpr uint64_t TESLA_FIX_CODE = 0x00036B5564C725E6ULL;
    static constexpr uint32_t TESLA_MIN_BITS = 50;
    static constexpr uint32_t TESLA_GAP_MIN = 1000;

    // ---- inline G.E.-Thomas Manchester FSM (ported from manchester_decoder.c) ----
    enum ManchesterState : uint8_t { Start1 = 0, Mid1 = 1, Mid0 = 2, Start0 = 3 };
    enum ManchesterEvent : uint8_t {
        EventShortLow = 0, EventShortHigh = 2,
        EventLongLow = 4, EventLongHigh = 6, EventReset = 8
    };
    uint8_t manchState_ = Mid1;

    ManchesterEvent classify(bool level, uint32_t duration) const {
        auto& t = getTiming();
        if (duration >= TESLA_GAP_MIN) return EventReset;
        if (DURATION_DIFF(duration, t.te_short) < t.te_delta) {
            return level ? EventShortHigh : EventShortLow;
        }
        if (DURATION_DIFF(duration, t.te_long) < t.te_delta) {
            return level ? EventLongHigh : EventLongLow;
        }
        return EventReset;
    }

    bool manchAdvance(ManchesterEvent event, bool* dataOut) {
        static const uint8_t transitions[] = {0b00000001, 0b10010001, 0b10011011, 0b11111011};
        bool result = false;
        uint8_t ns;
        if (event == EventReset) {
            ns = Mid1;
        } else {
            ns = (transitions[manchState_] >> event) & 0x3;
            if (ns == manchState_) {
                ns = Mid1;
            } else if (ns == Mid0) {
                if (dataOut) *dataOut = false;
                result = true;
            } else if (ns == Mid1) {
                if (dataOut) *dataOut = true;
                result = true;
            }
        }
        manchState_ = ns;
        return result;
    }

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = TESLA_FIX_CODE;
        result_.dataBits = (uint16_t)TESLA_MIN_BITS;
        result_.serial = 0;
        result_.button = 0;
        result_.counter = 0;
        result_.crcValid = true;      // fixed code is self-validating
        result_.encrypted = false;
        result_.canEmulate = true;
        result_.type = "Charge Port";
        result_.presetName = "AM270";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPTeslaCharge)
