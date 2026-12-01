#pragma once
/**
 * @file PPMazdaInfinity.h
 * @brief Mazda Infinity key fob protocol decoder/encoder.
 *
 * Manchester, Te=250us (te_delta ~62), OOK/AM. On the air:
 *   12x Manchester(0xFF) preamble, gap, sync FF FF D7, 8 payload bytes
 *   (one's-complemented on wire), trailer 0x5A.
 * Logical 8-byte payload: b0..b3 UID, b4 button, b5/b6 counter (bit-interleaved),
 * b7 = additive checksum of b0..b6. Whitening on build: checksum -> counter
 * interleave (self-inverse) -> data whitening keyed by popcount(b7)&1 (XOR,
 * self-inverse) -> one's-complement. Decode reverses it.
 * TX implemented: a clean static Manchester encoder (exact inverse of decode).
 * Faithful port of valkyrie-firmware lib/subghz/protocols/mazda_infinity.c
 */

#include "PPProtocol.h"
#include <vector>

class PPMazdaInfinity : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Mazda Infinity";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {250, 500, 62, 64};
        return t;
    }

    void reset() override {
        resetDecoder();
        cellCount_ = 0;
        lastValid_ = false;
    }

    bool feed(bool level, uint32_t duration) override {
        switch (parserStep_) {
        case StepReset:
            if (isShort(duration)) {
                cellCount_ = 0;
                parserStep_ = StepData;
                pushCell(level);
            } else if (isLong(duration)) {
                cellCount_ = 0;
                parserStep_ = StepData;
                pushCell(level);
                pushCell(level);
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
                parserStep_ = StepReset;
                if (found) return true;
            }
            break;
        }
        return false;
    }

    // Static Manchester encoder: logical payload (result.data, 64-bit MSB-first
    // over b0..b7) -> wire bytes -> 12x 0xFF preamble + FF FF D7 + 8 wire bytes
    // + 0x5A trailer. bit1 = HIGH 250 / LOW 250; bit0 = LOW 250 / HIGH 250.
    std::vector<PPPulse> generatePulseData(const PPDecodeResult& r) override {
        uint8_t logical[8];
        for (int i = 0; i < 8; i++) logical[i] = (uint8_t)((r.data >> ((7 - i) * 8)) & 0xFF);

        uint8_t wire[8];
        logicalToWire(logical, wire);

        std::vector<PPPulse> raw;
        auto emitBit = [&](int v) {
            if (v) { raw.push_back({(int32_t)TE}); raw.push_back({-(int32_t)TE}); }
            else   { raw.push_back({-(int32_t)TE}); raw.push_back({(int32_t)TE}); }
        };
        auto emitByte = [&](uint8_t b) {
            for (int i = 7; i >= 0; i--) emitBit((b >> i) & 1);
        };

        for (int i = 0; i < 12; i++) emitByte(0xFF);  // preamble
        emitByte(0xFF); emitByte(0xFF); emitByte(0xD7);  // sync
        for (int i = 0; i < 8; i++) emitByte(wire[i]);   // data
        emitByte(0x5A);                                  // trailer

        // Merge consecutive same-level pulses (real RF behaviour).
        std::vector<PPPulse> out;
        for (auto& p : raw) {
            if (!out.empty() && ((out.back().duration > 0) == (p.duration > 0)))
                out.back().duration += p.duration;
            else
                out.push_back(p);
        }
        return out;
    }

private:
    enum { StepReset = 0, StepData };
    static constexpr uint32_t TE = 250;
    static constexpr uint32_t TE_DELTA = 62;
    static constexpr uint16_t WINDOW_BYTES = 12;   // sync(3)+data(8)+trailer(1)
    static constexpr uint16_t WINDOW_CELLS = WINDOW_BYTES * 8 * 2;

    uint8_t cells_[WINDOW_CELLS] = {};
    uint16_t cellCount_ = 0;
    uint8_t lastLogical_[8] = {};
    bool lastValid_ = false;

    static bool isShort(uint32_t d) { return DURATION_DIFF(d, TE) < TE_DELTA; }
    static bool isLong(uint32_t d) { return DURATION_DIFF(d, TE * 2) < TE_DELTA; }

    static uint8_t parity8(uint8_t v) {
        v ^= (uint8_t)(v >> 4); v ^= (uint8_t)(v >> 2); v ^= (uint8_t)(v >> 1);
        return (uint8_t)(v & 1);
    }
    static uint8_t checksum(const uint8_t b[8]) {
        uint32_t s = 0;
        for (int i = 0; i < 7; i++) s += b[i];
        return (uint8_t)(s & 0xFF);
    }
    static void interleave(uint8_t b[8]) {  // self-inverse
        uint8_t b5 = b[5], b6 = b[6];
        b[5] = (uint8_t)((b5 & 0xAA) | (b6 & 0x55));
        b[6] = (uint8_t)((b5 & 0x55) | (b6 & 0xAA));
    }
    static void whiten(uint8_t b[8]) {  // self-inverse XOR keyed by popcount(b7)&1
        if (parity8(b[7]) == 1) {
            for (int k = 0; k < 6; k++) b[k] ^= b[6];
        } else {
            b[0] ^= b[5]; b[1] ^= b[5]; b[2] ^= b[5];
            b[3] ^= b[5]; b[4] ^= b[5]; b[6] ^= b[5];
        }
    }

    // wire -> un-invert -> un-whiten -> de-interleave
    static void wireToLogical(const uint8_t wire[8], uint8_t logical[8]) {
        uint8_t b[8];
        for (int i = 0; i < 8; i++) b[i] = (uint8_t)(255 - wire[i]);
        whiten(b);
        interleave(b);
        for (int i = 0; i < 8; i++) logical[i] = b[i];
    }
    // logical -> checksum -> interleave -> whiten -> one's-complement
    static void logicalToWire(const uint8_t logical[8], uint8_t wire[8]) {
        uint8_t b[8];
        for (int i = 0; i < 8; i++) b[i] = logical[i];
        b[7] = checksum(b);
        interleave(b);
        whiten(b);
        for (int i = 0; i < 8; i++) wire[i] = (uint8_t)(255 - b[i]);
    }

    static uint32_t uid(const uint8_t l[8]) {
        return ((uint32_t)l[0] << 24) | ((uint32_t)l[1] << 16) | ((uint32_t)l[2] << 8) | l[3];
    }
    static bool frameValid(const uint8_t l[8]) {
        uint32_t u = uid(l);
        return u != 0u && u != 0xFFFFFFFFu;
    }

    // Decode `bytes` bytes MSB-first from cells at `off`. HIGH,LOW->1; LOW,HIGH->0.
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
        const uint16_t need = WINDOW_CELLS;
        if (cellCount_ < need) return false;
        uint16_t maxOff = (uint16_t)(cellCount_ - need);
        for (uint16_t off = 0; off <= maxOff; off += 2) {
            uint8_t win[WINDOW_BYTES];
            if (!cellsToBytes(cells_, off, win, WINDOW_BYTES)) continue;
            if (win[0] != 0xFF || win[1] != 0xFF || win[2] != 0xD7) continue;
            if (win[WINDOW_BYTES - 1] != 0x5A) continue;

            const uint8_t* wire = &win[3];
            uint8_t logical[8];
            wireToLogical(wire, logical);
            if (!frameValid(logical)) continue;

            bool csOk = (logical[7] == checksum(logical));
            if (lastValid_ && memcmp(lastLogical_, logical, 8) == 0) return false;

            memcpy(lastLogical_, logical, 8);
            lastValid_ = true;

            uint64_t data = 0;
            for (int i = 0; i < 8; i++) data = (data << 8) | logical[i];
            result_.data = data;
            result_.dataBits = 64;
            result_.protocolName = PROTOCOL_NAME;
            result_.serial = uid(logical);
            result_.button = logical[4];
            result_.counter = (uint32_t)(((uint16_t)logical[5] << 8) | logical[6]);
            result_.crc = logical[7];
            result_.crcValid = csOk;
            result_.encrypted = false;
            result_.canEmulate = true;
            return true;
        }
        return false;
    }

    // Push a half-cell; on a full window decode attempt. Returns true if a new
    // frame was decoded.
    bool pushCell(bool level) {
        if (cellCount_ < WINDOW_CELLS) {
            cells_[cellCount_++] = level ? 1 : 0;
        } else {
            memmove(cells_, &cells_[1], WINDOW_CELLS - 1);
            cells_[WINDOW_CELLS - 1] = level ? 1 : 0;
        }
        return tryDecode();
    }
};

PP_REGISTER_PROTOCOL(PPMazdaInfinity)
