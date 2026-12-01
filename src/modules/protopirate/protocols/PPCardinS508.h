#pragma once
/**
 * @file PPCardinS508.h
 * @brief Cardin S508 128-bit Manchester rolling-code decoder (decode-only).
 *
 * Manchester (FM, 868 MHz): short ~100us / long ~200us pulses, level-dependent
 * amplitude windows. A 12-bit sync word (0x0CF4 / inverted 0x030B) locks the
 * frame, then 128 payload bits are accumulated into data2(hi)/data(lo). A frame
 * is reported only when two identical payloads are seen back-to-back.
 * Ported faithfully from Valkyrie subghz cardin_s508.c + toolbox manchester_decoder.c
 *
 * Decode-only: upstream encoder struct is NULL (SubGhzProtocolTypeDynamic, no TX).
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPCardinS508 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Cardin S508";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {100, 200, 50, 128};
        return t;
    }

    void reset() override {
        resetDecoder();
        resetAccumulators();
        haveLast_ = false;
    }

    bool feed(bool level, uint32_t duration) override {
        bool isShort;
        if (!classify(level, duration, &isShort)) {
            resetAccumulators();
            return false;
        }

        // ManchesterEvent values: ShortLow=0, ShortHigh=2, LongLow=4, LongHigh=6
        uint8_t event;
        if (isShort) {
            event = level ? 2 : 0;
        } else {
            event = level ? 6 : 4;
        }

        bool data = false;
        if (manchesterAdvance(event, &data)) {
            return addManchesterBit(data);
        }
        return false;
    }

private:
    // --- Cardin classification windows ---
    static constexpr uint32_t PULSE_MIN    = 40;
    static constexpr uint32_t HI_SHORT_MAX = 165;
    static constexpr uint32_t HI_LONG_MAX  = 340;
    static constexpr uint32_t LO_SHORT_MAX = 135;
    static constexpr uint32_t LO_LONG_MAX  = 300;

    static constexpr uint16_t SYNC      = 0x0CF4u;
    static constexpr uint16_t SYNC_INV  = 0x030Bu;
    static constexpr uint16_t SYNC_MASK = 0x0FFFu;
    static constexpr uint16_t PAYLOAD_BITS = 128u;

    // Manchester decoder state (mirrors toolbox manchester_decoder.c)
    // States: Start1=0, Mid1=1, Mid0=2, Start0=3. Reset state = Mid1.
    uint8_t  manchesterState_ = 1;

    uint16_t syncShift_    = 0;
    uint16_t payloadCount_ = 0;
    uint64_t payloadHi_    = 0;
    uint64_t payloadLo_    = 0;
    bool     syncLocked_   = false;
    bool     inverted_     = false;
    uint64_t lastHi_       = 0;
    uint64_t lastLo_       = 0;
    bool     haveLast_     = false;

    void resetAccumulators() {
        syncShift_    = 0;
        syncLocked_   = false;
        inverted_     = false;
        payloadHi_    = 0;
        payloadLo_    = 0;
        payloadCount_ = 0;
        manchesterState_ = 1;  // reset state = Mid1
    }

    // Faithful port of manchester_advance(). Returns true when a bit is produced.
    bool manchesterAdvance(uint8_t event, bool* data) {
        static const uint8_t transitions[] = {0b00000001, 0b10010001, 0b10011011, 0b11111011};
        bool result = false;
        uint8_t newState = (transitions[manchesterState_] >> event) & 0x3;
        if (newState == manchesterState_) {
            newState = 1;  // reset state = Mid1
        } else {
            if (newState == 2) {        // Mid0 -> bit 0
                if (data) *data = false;
                result = true;
            } else if (newState == 1) { // Mid1 -> bit 1
                if (data) *data = true;
                result = true;
            }
        }
        manchesterState_ = newState;
        return result;
    }

    static bool classify(bool level, uint32_t duration, bool* isShort) {
        if (duration < PULSE_MIN) return false;
        uint32_t shortMax = level ? HI_SHORT_MAX : LO_SHORT_MAX;
        uint32_t longMax  = level ? HI_LONG_MAX : LO_LONG_MAX;
        if (duration < shortMax) {
            *isShort = true;
            return true;
        }
        if (duration < longMax) {
            *isShort = false;
            return true;
        }
        return false;
    }

    bool addManchesterBit(bool bit) {
        if (!syncLocked_) {
            syncShift_ = ((syncShift_ << 1) | (bit ? 1u : 0u)) & SYNC_MASK;
            if (syncShift_ == SYNC) {
                syncLocked_ = true;
                inverted_ = false;
            } else if (syncShift_ == SYNC_INV) {
                syncLocked_ = true;
                inverted_ = true;
            } else {
                return false;
            }
            payloadHi_ = 0;
            payloadLo_ = 0;
            payloadCount_ = 0;
            return false;
        }

        payloadHi_ = (payloadHi_ << 1) | (payloadLo_ >> 63);
        payloadLo_ = (payloadLo_ << 1) | (bit ? 1u : 0u);
        if (++payloadCount_ < PAYLOAD_BITS) {
            return false;
        }

        uint64_t hi = inverted_ ? ~payloadHi_ : payloadHi_;
        uint64_t lo = inverted_ ? ~payloadLo_ : payloadLo_;
        bool match = haveLast_ && (lastHi_ == hi) && (lastLo_ == lo);
        lastHi_ = hi;
        lastLo_ = lo;
        haveLast_ = true;
        syncLocked_ = false;
        syncShift_ = 0;
        if (!match) {
            return false;
        }

        result_.data = lo;
        result_.data2 = hi;
        result_.dataBits = PAYLOAD_BITS;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = 0;
        result_.button = 0;
        result_.counter = 0;
        result_.crc = 0;
        result_.crcValid = false;
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.type = nullptr;
        result_.presetName = "FM476";  // upstream flag = FM/868; exact deviation unspecified
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPCardinS508)
