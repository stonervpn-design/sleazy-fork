#pragma once
/**
 * @file PPHundai.h
 * @brief Hundai (new Hyundai) key fob protocol decoder/encoder.
 *
 * Manchester, Te=500us (te_delta ~125), OOK/AM. Per press (sent twice):
 *   header LOW 4500 / HIGH 1000 / LOW 500, 32x 0x55 preamble (MSB-first),
 *   9 payload bytes (MSB-first). bit1 = HIGH 500 / LOW 500; bit0 = LOW 500 /
 *   HIGH 500. Decoder collects half-cells and anchors on the 4 trailing 0x55
 *   preamble bytes before the 9-byte body.
 * Logical 9-byte payload: b0..b3 UID, b5 low nibble = button, b6 = counter,
 * b7 hi nibble = rolling key index. Rolling code, no key -> TX is byte-identical
 * replay (a clean static Manchester encoder), implemented here.
 * 72 bits: result.data2 holds b0, result.data holds b1..b8.
 * Faithful port of valkyrie-firmware lib/subghz/protocols/hundai.c
 */

#include "PPProtocol.h"
#include <vector>

class PPHundai : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Hundai";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {500, 1000, 125, 72};
        return t;
    }

    void reset() override {
        resetDecoder();
        cellCount_ = 0;
        lastReportedValid_ = false;
    }

    bool feed(bool level, uint32_t duration) override {
        switch (parserStep_) {
        case StepReset:
            if (!level && duration >= BOUNDARY_MIN) {
                cellCount_ = 0;
                parserStep_ = StepData;
            }
            break;

        case StepData:
            if (isShort(duration)) {
                if (pushCell(level)) return true;
            } else if (isLong(duration)) {
                if (pushCell(level)) return true;
                if (pushCell(level)) return true;
            } else {
                bool found = tryDecode();
                cellCount_ = 0;
                if (!level && duration >= BOUNDARY_MIN) {
                    parserStep_ = StepData;
                } else {
                    parserStep_ = StepReset;
                }
                if (found) return true;
            }
            break;
        }
        return false;
    }

    // Static Manchester replay encoder: reconstruct the 9 raw bytes (b0 from
    // data2, b1..b8 from data) and rebuild ONE frame:
    //   header LOW 4500 / HIGH 1000 / LOW 500, 32x 0x55, 9 body bytes.
    // bit1 = HIGH 500 / LOW 500; bit0 = LOW 500 / HIGH 500. emulate() repeats it.
    std::vector<PPPulse> generatePulseData(const PPDecodeResult& r) override {
        uint8_t raw[9];
        raw[0] = (uint8_t)(r.data2 & 0xFF);
        for (int i = 1; i < 9; i++) raw[i] = (uint8_t)((r.data >> ((8 - i) * 8)) & 0xFF);

        std::vector<PPPulse> out;
        // Header
        out.push_back({-(int32_t)HDR_LOW});
        out.push_back({(int32_t)HDR_HIGH});
        out.push_back({-(int32_t)HDR_LOW2});

        std::vector<PPPulse> raws;
        auto emitBit = [&](int v) {
            if (v) { raws.push_back({(int32_t)TE}); raws.push_back({-(int32_t)TE}); }
            else   { raws.push_back({-(int32_t)TE}); raws.push_back({(int32_t)TE}); }
        };
        auto emitByte = [&](uint8_t b) {
            for (int i = 7; i >= 0; i--) emitBit((b >> i) & 1);
        };

        for (int i = 0; i < 32; i++) emitByte(0x55);  // preamble
        for (int i = 0; i < 9; i++) emitByte(raw[i]);  // body

        // Merge consecutive same-level pulses (real RF behaviour).
        std::vector<PPPulse> merged;
        for (auto& p : raws) {
            if (!merged.empty() && ((merged.back().duration > 0) == (p.duration > 0)))
                merged.back().duration += p.duration;
            else
                merged.push_back(p);
        }
        for (auto& p : merged) out.push_back(p);
        return out;
    }

private:
    enum { StepReset = 0, StepData };
    static constexpr uint32_t TE = 500;
    static constexpr uint32_t TE_DELTA = 125;
    static constexpr uint32_t HDR_LOW = 4500, HDR_HIGH = 1000, HDR_LOW2 = 500;
    static constexpr uint32_t BOUNDARY_MIN = 1500;
    static constexpr uint8_t PREAMBLE_BYTE = 0x55;
    static constexpr int WIRE_BYTES = 9;
    static constexpr int ANCHOR_BYTES = 4;
    static constexpr int TAIL_BYTES = ANCHOR_BYTES + WIRE_BYTES;  // 13
    static constexpr uint16_t CELL_CAPACITY = ((32 + WIRE_BYTES + 4) * 8 * 2) + 8;

    uint8_t cells_[CELL_CAPACITY] = {};
    uint16_t cellCount_ = 0;
    uint8_t lastReported_[WIRE_BYTES] = {};
    bool lastReportedValid_ = false;

    static bool isShort(uint32_t d) { return DURATION_DIFF(d, TE) < TE_DELTA; }
    static bool isLong(uint32_t d) { return DURATION_DIFF(d, TE * 2) < TE_DELTA; }

    static uint32_t uid(const uint8_t raw[WIRE_BYTES]) {
        return ((uint32_t)raw[0] << 24) | ((uint32_t)raw[1] << 16) | ((uint32_t)raw[2] << 8) |
               raw[3];
    }
    static bool frameValid(const uint8_t raw[WIRE_BYTES]) {
        uint32_t u = uid(raw);
        return u != 0u && u != 0xFFFFFFFFu;
    }

    static bool cellsToBytes(const uint8_t* cells, uint16_t off, uint8_t* out, int bytes) {
        for (int b = 0; b < bytes * 8; b++) {
            uint8_t first = cells[off + b * 2];
            uint8_t second = cells[off + b * 2 + 1];
            if (first == second) return false;
            bool value = (first != 0) && (second == 0);
            if (b % 8 == 0) out[b / 8] = 0;
            if (value) out[b / 8] |= (uint8_t)(1 << (7 - (b & 7)));
        }
        return true;
    }

    bool tryDecode() {
        const uint16_t tailCells = TAIL_BYTES * 8 * 2;
        if (cellCount_ < tailCells) return false;
        uint16_t off = (uint16_t)(cellCount_ - tailCells);
        uint8_t win[TAIL_BYTES];
        if (!cellsToBytes(cells_, off, win, TAIL_BYTES)) return false;
        for (int i = 0; i < ANCHOR_BYTES; i++) {
            if (win[i] != PREAMBLE_BYTE) return false;
        }
        const uint8_t* frame = &win[ANCHOR_BYTES];
        if (!frameValid(frame)) return false;

        if (lastReportedValid_ && memcmp(lastReported_, frame, WIRE_BYTES) == 0) return false;
        memcpy(lastReported_, frame, WIRE_BYTES);
        lastReportedValid_ = true;

        uint64_t data = 0;
        for (int i = 1; i < WIRE_BYTES; i++) data = (data << 8) | frame[i];
        result_.data = data;
        result_.data2 = frame[0];
        result_.dataBits = 72;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = uid(frame);
        result_.button = (uint8_t)(frame[5] & 0x0F);
        result_.counter = frame[6];
        result_.crcValid = true;  // no in-frame CRC; UID validity gate passed
        result_.encrypted = false;
        result_.canEmulate = true;
        return true;
    }

    bool pushCell(bool level) {
        if (cellCount_ < CELL_CAPACITY) {
            cells_[cellCount_++] = level ? 1 : 0;
        } else {
            memmove(cells_, &cells_[1], CELL_CAPACITY - 1);
            cells_[CELL_CAPACITY - 1] = level ? 1 : 0;
        }
        return tryDecode();
    }
};

PP_REGISTER_PROTOCOL(PPHundai)
