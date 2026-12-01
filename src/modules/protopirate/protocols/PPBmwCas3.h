#pragma once
/**
 * @file PPBmwCas3.h
 * @brief BMW CAS3/CAS4 PPM key fob decoder.
 *
 * Constant ~250µs marks; a ~500µs space = 0, a ~1500µs space = 1. Each frame
 * follows two back-to-back sync intervals of at least 10ms. 64..128 bits.
 * The payload is AES encrypted, so it is identified structurally and kept
 * verbatim (no field split, no key). Decode-only: upstream TX is an external
 * encode_plugin ("enc_bmw_cas3"), so no encoder is ported here.
 * Ported from Valkyrie bmw_cas3.c
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPBmwCas3 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "BMW CAS3";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        // mark 250µs; min 64 bits for a valid frame.
        static const PPTimingConst t = {250, 1500, 250, 64};
        return t;
    }

    void reset() override {
        resetDecoder();
        step_ = StepSync;
        syncCount_ = 0;
        bitCount_ = 0;
        memset(bits_, 0, sizeof(bits_));
    }

    bool feed(bool level, uint32_t duration) override {
        switch (step_) {
        case StepSync:
            if (duration >= SYNC_MIN_US) {
                if (++syncCount_ >= 2) {
                    step_ = StepMark;
                    bitCount_ = 0;
                    memset(bits_, 0, sizeof(bits_));
                }
            } else {
                syncCount_ = 0;
            }
            break;

        case StepMark:
            if (level && duration >= MARK_MIN_US && duration <= MARK_MAX_US) {
                step_ = StepSpace;
            } else {
                bool f = finish();
                resync(duration);
                if (f) return true;
            }
            break;

        case StepSpace: {
            int8_t bit = -1;
            if (!level) {
                if (duration >= ZERO_MIN_US && duration <= ZERO_MAX_US) {
                    bit = 0;
                } else if (duration >= ONE_MIN_US && duration <= ONE_MAX_US) {
                    bit = 1;
                }
            }
            if (bit < 0) {
                bool f = finish();
                resync(duration);
                if (f) return true;
                break;
            }
            if (bit) bits_[bitCount_ / 8] |= (uint8_t)(0x80 >> (bitCount_ % 8));
            bitCount_++;
            if (bitCount_ >= MAX_BITS) {
                bool f = finish();
                step_ = StepSync;
                syncCount_ = 0;
                if (f) return true;
            } else {
                step_ = StepMark;
            }
            break;
        }

        default:
            step_ = StepSync;
            syncCount_ = 0;
            break;
        }
        return false;
    }

private:
    static constexpr uint32_t SYNC_MIN_US = 10000;
    static constexpr uint32_t MARK_MIN_US = 100;
    static constexpr uint32_t MARK_MAX_US = 400;
    static constexpr uint32_t ZERO_MIN_US = 300;
    static constexpr uint32_t ZERO_MAX_US = 700;
    static constexpr uint32_t ONE_MIN_US  = 1050;
    static constexpr uint32_t ONE_MAX_US  = 1950;
    static constexpr uint8_t  MIN_BITS    = 64;
    static constexpr uint8_t  MAX_BITS    = 128;

    enum { StepSync = 0, StepMark, StepSpace };

    uint8_t step_      = StepSync;
    uint8_t syncCount_ = 0;
    uint8_t bitCount_  = 0;
    uint8_t bits_[MAX_BITS / 8] = {0};

    void resync(uint32_t duration) {
        step_ = StepSync;
        syncCount_ = (duration >= SYNC_MIN_US) ? 1 : 0;
    }

    // Returns true if a valid frame was assembled into result_.
    bool finish() {
        bool found = false;
        if (bitCount_ >= MIN_BITS) {
            uint64_t data = 0, data2 = 0;
            for (uint8_t i = 0; i < bitCount_; i++) {
                uint8_t bit = (bits_[i / 8] >> (7 - (i % 8))) & 1;
                if (i < 64) data = (data << 1) | bit;
                else        data2 = (data2 << 1) | bit;
            }
            result_.data = data;
            result_.data2 = data2;
            result_.dataBits = bitCount_;
            result_.protocolName = PROTOCOL_NAME;
            result_.serial = (uint32_t)(data >> 32);
            result_.encrypted = true;   // AES payload, kept verbatim
            result_.canEmulate = false;
            found = true;
        }
        bitCount_ = 0;
        return found;
    }
};

PP_REGISTER_PROTOCOL(PPBmwCas3)
