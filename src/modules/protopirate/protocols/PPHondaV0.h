#pragma once
/**
 * @file PPHondaV0.h
 * @brief Honda V0 key fob protocol decoder/encoder.
 *
 * Pulse-pair (balanced PWM) line coding: te_short=250us, te_long=500us.
 * A "cell" is a (HIGH,LOW) pair; short pair -> bit 0, long pair -> bit 1.
 * Preamble = >=16 short pairs; frame = 60 bits (4-bit 0xF header + 56-bit
 * payload). A HIGH >= 700us terminates the frame. 2-FSK modulation.
 * Ported from Valkyrie honda_v0.c (decoder + inline pulse-pair encoder).
 */

#include "PPProtocol.h"

class PPHondaV0 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Honda V0";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {TE_SHORT, TE_LONG, DELTA, PAYLOAD_BITS};
        return t;
    }

    void reset() override {
        resetDecoder();
        haveHi_ = false;
        hiDur_ = 0;
        resetSm();
    }

    bool feed(bool level, uint32_t duration) override {
        found_ = false;

        if(level) {
            // HIGH. A long HIGH is the frame terminator, not part of a pair.
            if(duration >= TERM) {
                if(step_ == StepFrame) finish();
                resetSm();
                haveHi_ = false;
                return found_;
            }
            if(haveHi_) {
                // Two HIGHs with no intervening LOW: broken alternation.
                if(step_ == StepFrame) finish();
                resetSm();
            }
            hiDur_ = duration;
            haveHi_ = true;
            return found_;
        }

        // LOW: complete the (HIGH,LOW) pair.
        if(!haveHi_) {
            if(step_ == StepFrame) finish();
            resetSm();
            return found_;
        }
        haveHi_ = false;

        bool ss = isShort(hiDur_) && isShort(duration);
        bool ll = isLong(hiDur_) && isLong(duration);
        if(!ss && !ll) {
            if(step_ == StepFrame) finish();
            resetSm();
            return found_;
        }
        cell(ss, ll);
        return found_;
    }

    // Faithful port of the inline Honda V0 pulse-pair waveform emission:
    // [24 short preamble pairs][60-bit frame: bit1=long pair, bit0=short pair]
    // [long-HIGH terminator][tail gap]. The 60-bit frame is 0xF header + the
    // stored 56-bit payload (pure replay; the upstream counter-roll is a
    // forward-code operation, not implemented in this pass).
    std::vector<PPPulse> generatePulseData(const PPDecodeResult& r) override {
        std::vector<PPPulse> p;
        uint64_t payload = r.data & 0x00FFFFFFFFFFFFFFULL;      // 56-bit payload
        uint64_t frame = ((uint64_t)HEADER << PAYLOAD_BITS) | payload; // 60-bit

        for(int i = 0; i < PREAMBLE_PAIRS; i++) {
            p.push_back({(int32_t)TE_SHORT});
            p.push_back({-(int32_t)TE_SHORT});
        }
        for(int i = FRAME_BITS - 1; i >= 0; i--) {
            int32_t te = ((frame >> i) & 1) ? (int32_t)TE_LONG : (int32_t)TE_SHORT;
            p.push_back({te});
            p.push_back({-te});
        }
        p.push_back({(int32_t)TERM_HIGH});
        p.push_back({-(int32_t)TAIL_GAP});
        return p;
    }

private:
    static constexpr uint32_t TE_SHORT = 250;
    static constexpr uint32_t TE_LONG  = 500;
    static constexpr uint32_t DELTA    = 120;
    static constexpr uint32_t TERM     = 700;   // HIGH >= this terminates frame
    static constexpr uint16_t PRE_MIN  = 16;    // min short preamble pairs
    static constexpr uint16_t FRAME_BITS   = 60;
    static constexpr uint16_t PAYLOAD_BITS = 56;
    static constexpr uint8_t  HEADER   = 0xF;

    static constexpr int      PREAMBLE_PAIRS = 24;
    static constexpr uint32_t TERM_HIGH = 1000;
    static constexpr uint32_t TAIL_GAP  = 8000;

    enum { StepReset = 0, StepPreamble, StepFrame };

    uint8_t  step_ = StepReset;
    bool     haveHi_ = false;
    uint32_t hiDur_ = 0;
    uint16_t shortPre_ = 0;
    uint8_t  bits_[FRAME_BITS + 2] = {0};
    uint16_t nbits_ = 0;
    bool     found_ = false;

    static bool isShort(uint32_t d) { return DURATION_DIFF(d, TE_SHORT) < DELTA; }
    static bool isLong(uint32_t d)  { return DURATION_DIFF(d, TE_LONG) < DELTA; }

    void resetSm() {
        step_ = StepReset;
        shortPre_ = 0;
        nbits_ = 0;
    }

    void cell(bool ss, bool ll) {
        switch(step_) {
        case StepReset:
            if(ss) { step_ = StepPreamble; shortPre_ = 1; }
            break;
        case StepPreamble:
            if(ss) {
                shortPre_++;
            } else if(ll && shortPre_ >= PRE_MIN) {
                step_ = StepFrame;
                nbits_ = 0;
                bits_[nbits_++] = 1;   // first long pair = header MSB
            } else {
                resetSm();
            }
            break;
        case StepFrame:
            if(nbits_ < FRAME_BITS) bits_[nbits_++] = ll ? 1 : 0;
            if(nbits_ >= FRAME_BITS) { finish(); resetSm(); }
            break;
        }
    }

    void finish() {
        if(nbits_ != FRAME_BITS) return;
        const uint8_t* b = bits_;
        if(!(b[0] && b[1] && b[2] && b[3])) return;  // header 0xF

        uint64_t val = 0;  // 56-bit payload = bits[4:60]
        for(int i = 4; i < FRAME_BITS; i++) val = (val << 1) | b[i];

        uint32_t seq = (uint32_t)((val >> 40) & 0xFFFF);   // cmd<<8 | counter
        uint32_t id = (uint32_t)((val >> 16) & 0xFFFFFF);  // serial
        uint8_t byte5 = (uint8_t)((val >> 8) & 0xFF);

        if(id == 0 || id == 0xFFFFFF) return;
        if(seq == 0 || seq == 0xFFFF) return;

        result_.data = val;
        result_.data2 = 0;
        result_.dataBits = PAYLOAD_BITS;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = id;
        result_.button = byte5 & 0x0F;
        result_.counter = seq & 0xFF;
        result_.crc = 0;
        result_.crcValid = true;
        result_.type = nullptr;
        result_.encrypted = false;
        result_.canEmulate = true;
        result_.presetName = "FM476";
        found_ = true;
    }
};

PP_REGISTER_PROTOCOL(PPHondaV0)
