# Sleazy Crow v2.3.6-beta

**Headline:** the firmware builds again (it did not compile at all before this), and
receiving RAW is fixed.

## Fixes

- **Build was completely broken.** The Peugeot key-fob decoder (`PPPeugotV0.h`) had a
  private helper named `bitSet()`. Arduino's core defines `bitSet()` as a function-like
  macro, so the compiler rewrote both the method and its call sites into nonsense
  (`expected unqualified-id`, `lvalue required`). Any build that included that decoder
  failed at compile time — so there was no flashable firmware. Renamed the helper to
  `setBit()`.

- **Receiving RAW produced inverted / garbled captures.** The edge-capture ISR only
  stored the *duration* between radio edges and reconstructed each pulse's HIGH/LOW
  purely from its odd/even position in the buffer. Two problems fell out of that:
  1. A sub-threshold (`<50 µs`) glitch mid-capture was **dropped**, which shifted the
     odd/even parity and flipped the HIGH/LOW of **every pulse after it** — the saved
     `.sub` then replayed inverted (carrier during what should be gaps). Short glitches
     are now *folded into* the surrounding pulse instead of dropped, so the alternation
     is preserved.
  2. The first pulse's level was hard-assumed HIGH. It is now sampled from the real GDO0
     line level when capture starts (and falls back to HIGH, which is correct for an idle
     OOK line). The `.sub` writer emits the real sign instead of always-positive-first.

  *Validated with a host test of the pulse/sign logic (included under
  `tools`/scratch during development). Still needs a final confirm over the air on a
  real board.*

- **Link failure / RAM overflow.** Moving the capture buffers into static RAM (an earlier
  ISR cache-safety fix) pushed the image ~1 KB past the ESP32 data segment — which only
  surfaced once the build above started linking. Per-radio capture depth trimmed from 2048
  to 1536 samples (still ~0.5 s of a typical capture; the streaming decoders drain the
  buffer continuously so they are unaffected).

- **Brute-force could hang and drop Bluetooth.** The per-code frequency retune waited on
  the shared radio bus with no timeout; if the nRF jammer grabbed the bus mid-attack the
  attack task blocked forever. It now times out after 2 s and skips that retune.

- **ProtoPirate decode-stop stack reuse.** If the decode task was stuck in an SD write
  past the 3 s stop wait, the module used to tear down and could recreate the task on the
  still-in-use static stack. It now defers teardown until the task actually exits.

- **Large-file RAW replay parser** now does its character checks on `unsigned char`
  (matches the fix already applied to the small-file parser) — avoids undefined behaviour
  on bytes ≥ 0x80.

## Build
- `platformio.ini` env `esp32dev`, Arduino core 3.2.1 / IDF 5.4 (as pinned).
- Flash: 65.6% (1,246,314 B). RAM: 37.1%.

## Not included
- No app (APK) change in this firmware-only beta; the mobile app is unchanged.
- RF fixes are reasoned + host-tested, **not yet hardware-confirmed over the air.**

🤖 Generated with [Claude Code](https://claude.com/claude-code)
