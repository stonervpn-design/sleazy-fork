#pragma once
/**
 * @file PPOpelV1.h
 * @brief Opel V1 (Vectra B) key fob protocol decoder/encoder.
 *
 * OOK (AM650), 150µs grid. Every symbol is a (LOW, HIGH) pair classified by the
 * pair sum (threshold 750µs): bit0 ~600µs, bit1 ~900µs, sync ~1200µs.
 * 60-bit frame MSB-first: [btn:4][header:24 = 0x978EFE][hop:32].
 * Button 0xA=Unlock, 0xB=Lock. Hop is a strong code-hopping cipher (unknown key)
 * — decode + replay only. Inline encoder ported faithfully.
 * Ported from Valkyrie opel_v1.c.
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPOpelV1 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Opel V1";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {TE * 2, TE * 3, 150, FRAME_BITS};
        return t;
    }

    void reset() override {
        resetDecoder();
        parserStep_ = StepPreamble;
        preCount_ = 0;
        lastData_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        if (!level) {
            bool got = false;
            if (parserStep_ == StepData) {
                if (decodeCountBit_ == FRAME_BITS) {
                    if (duration >= GAP_MIN) got = emit();
                    parserStep_ = StepPreamble;
                    preCount_ = 0;
                } else if (duration > 650) {
                    parserStep_ = StepPreamble;
                    preCount_ = 0;
                }
            }
            teLast_ = duration;
            return got;
        }

        // A HIGH closes a (LOW, HIGH) pair.
        uint32_t lo = teLast_;
        uint32_t hi = duration;
        uint32_t sum = lo + hi;
        teLast_ = 0;

        switch (parserStep_) {
        case StepPreamble:
            if (lo >= 150 && lo <= 500 && hi >= 150 && hi <= 450 && sum >= 450 && sum <= 800) {
                if (preCount_ < 0xFFFF) preCount_++;
            } else if (preCount_ >= PRE_MIN && lo >= 520 && lo <= 850 && hi >= 470 &&
                       hi <= 750 && sum >= 1030 && sum <= 1450) {
                parserStep_ = StepData;
                decodeData_ = 0;
                decodeCountBit_ = 0;
                preCount_ = 0;
            } else {
                preCount_ = 0;
            }
            break;

        case StepData:
            if (decodeCountBit_ >= FRAME_BITS || lo < 150 || hi < 150 || hi > 600 ||
                sum > BIT_MAX) {
                parserStep_ = StepPreamble;
                preCount_ = 0;
                break;
            }
            addBit(sum > BIT_SPLIT ? 1 : 0);
            break;
        }
        return false;
    }

    // TX: faithful port of opel_v1_build_upload, repeated for all 3 bursts.
    std::vector<PPPulse> generatePulseData(const PPDecodeResult& r) override {
        std::vector<PPPulse> pulses;
        for (int burst = 0; burst < BURSTS; burst++) {
            pulses.push_back({(int32_t)(TE * 2)});                 // lead HIGH
            for (int i = 1; i < PRE_TX; i++) {
                pulses.push_back({-(int32_t)(TE * 2)});
                pulses.push_back({(int32_t)(TE * 2)});
            }
            pulses.push_back({-(int32_t)(TE * 4)});                // sync LOW
            pulses.push_back({(int32_t)(TE * 4)});                 // sync HIGH
            for (int b = FRAME_BITS - 1; b >= 0; b--) {
                uint32_t te = ((r.data >> b) & 1) ? TE * 3 : TE * 2;
                pulses.push_back({-(int32_t)te});
                pulses.push_back({(int32_t)te});
            }
            pulses.push_back({-(int32_t)GAP_TX});                  // inter-frame gap
        }
        return pulses;
    }

private:
    static constexpr uint32_t FRAME_BITS = 60;
    static constexpr uint32_t TE = 150;
    static constexpr uint32_t BIT_SPLIT = 750;
    static constexpr uint32_t BIT_MAX = 1050;
    static constexpr uint16_t PRE_MIN = 3;
    static constexpr uint32_t GAP_MIN = 1000;
    static constexpr int PRE_TX = 12;
    static constexpr uint32_t GAP_TX = 2000;
    static constexpr int BURSTS = 3;
    static constexpr uint8_t BTN_UNLOCK = 0xA;
    static constexpr uint8_t BTN_LOCK = 0xB;
    static constexpr uint32_t HEADER = 0x978EFE;

    enum {
        StepPreamble = 0,
        StepData,
    };

    uint16_t preCount_ = 0;
    uint64_t lastData_ = 0;

    bool emit() {
        uint64_t data = decodeData_;
        if (((data >> 32) & 0xFFFFFF) != HEADER) return false;
        uint8_t btn = (uint8_t)((data >> 56) & 0xF);
        if (btn != BTN_UNLOCK && btn != BTN_LOCK) return false;
        if (data == lastData_) return false;
        lastData_ = data;

        result_.data = data;
        result_.dataBits = FRAME_BITS;
        result_.protocolName = PROTOCOL_NAME;
        result_.button = btn;
        result_.serial = (uint32_t)((data >> 32) & 0xFFFFFF);
        result_.counter = 0;  // no cleartext counter
        result_.encrypted = true;
        result_.canEmulate = true;
        result_.type = (btn == BTN_UNLOCK) ? "Unlock" : "Lock";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPOpelV1)
