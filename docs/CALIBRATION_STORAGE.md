# Calibration storage (`FS.h` / `FS_impl.h`)

The LittleFS side of calibration: **six** binary banks holding the amp-comp tables, the
three-point PW calibration, and the manual trims. One implementation serves both boards;
everything that differs between them is a count or a compile-time gate.

> 🔴 **Rewritten 2026-09-16.** The bank layout changed structurally: the three separate
> `PWCenter` / `PWHighLimit` / `PWLowLimit` files were **consolidated into one three-point
> `PWCal3Pt` bank**, and a new `AmpCompTopPair` bank was added. There is also a new RAM-only
> **PW pitch-tracking cache**. See [§8](#8-what-changed).

Algorithms that *produce* these numbers: [`AUTOTUNE.md`](AUTOTUNE.md). Operator workflow:
[`CALIBRATION_PROCEDURE.md`](CALIBRATION_PROCEDURE.md). Include order and the symbols the sketch
must provide: [`SKETCH_CONTRACT.md`](SKETCH_CONTRACT.md). The partition these banks share with
the presets: [`FILESYSTEM.md`](FILESYSTEM.md).

The preset record store (`pb00`…`pb63`) is a separate subsystem whose code lives in each sketch,
but it reaches in here: a host calibration restore calls `write_fs_bank()` and a calibration dump
reads the banks directly. Both are documented in [`PRESET_STORAGE.md`](PRESET_STORAGE.md).

**Safety rule for anyone editing this file: the on-flash byte format is fixed.** Bank sizes are
compile-time constants that the host tool, the bulk-restore path and the boot loader all derive
independently. Change one and existing boards silently read garbage.
[Invariants](#7-invariants--what-must-never-change).

---

## 1. Layout

| File | Role |
|------|------|
| `FS.h` | Sizes, RAM bank buffers, structs, prototypes. Included **from** each sketch's `include_all.h`, so it must not include `include_all.h` itself. |
| `FS_impl.h` | All definitions. Included **exactly once**, from the sketch's `FS.ino` shim. |

Both sketches keep one-line shims:

```cpp
// DCO6/FS.h      (if present)
#include "_shared/FS.h"
// DCO6/FS.ino
#include "_shared/FS_impl.h"
```

`FS.ino` sorts first among the sketch `.ino` files, so these definitions precede the autotune
impls in the merged translation unit, where most callers live. Arduino's prototype generator only
scans `.ino` files and a one-line shim gives it nothing, so **every externally callable function
is declared by hand in `FS.h`** — the same rule as the autotune `*_impl.h` pair.

---

## 2. On-flash format

All banks are flat little-endian arrays with no header, magic or version byte. Index =
oscillator (or PW channel); no padding.

| LittleFS file | Element | Count | Size constant | DCO3 | DCO4 / DCO6 |
|---|---|---|---|---|---|
| `voiceTables` | 22 pairs of `[freq_x100:u32][range_pwm:u32]` = 176 B per osc | `NUM_OSCILLATORS` | `FSBankSize` | **528 B** | **1408 B** |
| **`PWCal3Pt`** | **3 × `PWCalLimits` = 18 B per channel** | `NUM_PW_CHANNELS` | `FSPWBankSize` | **54 B** | **72 B** |
| **`AmpCompTopPair`** | **`u8` top valid pair index** | `NUM_OSCILLATORS` | `FSAmpCompTopPairBankSize` | **3 B** | **8 B** |
| `ManualOffset` | `i8` manual amp trim | `NUM_OSCILLATORS` | `FSManualOffsetBankSize` | 3 B | 8 B |
| `AmpComp440` | `u16` 440 Hz anchor (0 = never set) | `NUM_OSCILLATORS` | `FSAmpComp440BankSize` | 6 B | 16 B |
| `AmpCompDutyOffset` | `i16` duty target trim, 0.01 % units | `NUM_OSCILLATORS` | `FSAmpCompDutyOffsetBankSize` | 6 B | 16 B |

Per-osc slice of `voiceTables` is `FSVoiceDataSize` (176 B) and equals `chanLevelVoiceDataSize`
(44) `u32` words. Pair 0 is the lowest-frequency anchor, pair 1 the manual starting point,
pairs 2… the measured ladder.

A file on flash may be **longer** than its bank size (a leftover from a build with a different
oscillator count). That is harmless by design: readers always take the leading `FS*BankSize`
bytes and never the file's real length.

### 2.1 The three-point PW bank

```cpp
static constexpr uint8_t  kPWCalPoints            = 3;
static constexpr uint16_t FSPWLimitsPointDataSize = 6;   // sizeof(PWCalLimits)
static constexpr uint16_t FSPWDataSize            = FSPWLimitsPointDataSize * kPWCalPoints; // 18
static constexpr uint16_t FSPWBankSize            = FSPWDataSize * NUM_PW_CHANNELS;

struct PWCalLimits {
  uint16_t center;     ///< Center 50% duty pulse-width PWM counter value
  uint16_t lowLimit;   ///< Minimum narrow-pulse threshold before oscillator stall
  uint16_t highLimit;  ///< Maximum wide-pulse threshold before oscillator stall
};

extern PWCalLimits PW_CAL_LIMITS[NUM_PW_CHANNELS][kPWCalPoints];
```

**Why three points:** pulse-width behaviour is not constant across the keybed — the usable PW
window narrows as pitch rises. One centre/low/high triple per channel could only be right at one
frequency. Three anchors let the engine interpolate the limits against the note being played.

Anchor selection (`FS_impl.h`), driven off the amp-comp ladder:

| Point | Index | Target | Fallback |
|---|---|---|---|
| 0 LOW | `max(2, anchorIdx − 5)` | ~100 Hz | 110.0 Hz |
| 1 MID | `calReportAnchorPair`, else **10** | ~440 Hz anchor | 440.0 Hz |
| 2 HIGH | above the anchor | ~2800 Hz | 2800.0 Hz |

The fallbacks apply when a table is unmeasured or non-monotonic (`f0 <= 0`, `f1 <= f0`,
`f2 <= f1`), so a virgin board still gets a sane spread.

The three **writer** functions kept their original names and still exist —
`update_FS_PWCenter()`, `update_FS_PW_High_Limit()`, `update_FS_PW_Low_Limit()` — but they now
address fields inside `PWCal3Pt` rather than three separate files. There is also
`update_FS_PW_Channel(ch)` to write a whole channel's 18 bytes at once.
**Do not infer the on-disk layout from the function names.**

### 2.2 `AmpCompTopPair`

One `u8` per oscillator: the index of the **highest valid pair** in that oscillator's amp-comp
ladder. Written by `update_FS_AmpCompTopPair(oscIndex, value)`, cached in
`ampCompTopPair[NUM_OSCILLATORS]`.

It lets a partially calibrated oscillator be used up to where measurement actually succeeded,
instead of trusting the whole 22-pair table or discarding it. `calReportAnchorPair` also feeds
the PW anchor selection above.

---

## 3. The PW pitch-tracking cache (RAM only)

Not on flash — derived at load time by `precompute_pw_tracking_cache()`:

```cpp
#ifdef USE_FLOAT_VOICE_TASK
struct PWTrackCache {
  float f0, f1, f2;      // anchor frequencies in Hz
  float invF0;           // 1.0f / f0
  float invSpan01;       // 1.0f / (f1 - f0)
  float invSpan12;       // 1.0f / (f2 - f1)
};
#else
struct PWTrackCache {
  uint32_t f0, f1, f2;      // anchors in Q24
  uint32_t invF0;
  uint32_t invSpan01_q24;   // (1 << 24) / (f1 - f0)
  uint32_t invSpan12_q24;
};
#endif

extern PWTrackCache pwTrackCache[NUM_PW_CHANNELS];
```

The struct **changes shape with the voice engine** — float members under
`USE_FLOAT_VOICE_TASK`, Q24 otherwise. The reciprocals (`invF0`, `invSpan01`, `invSpan12`) are
precomputed so the voice task interpolates PW limits against pitch with multiplies only, never a
divide on the hot path. Same bake-on-write discipline as the CV scales
([`CV_MOD_SCALES.md`](../../DCO6/docs/CV_MOD_SCALES.md)).

Call `precompute_pw_tracking_cache()` after any path that changes `PW_CAL_LIMITS` — `init_FS()`
does it, a live PW recalibration must too.

---

## 4. Where the counts come from

| | DCO3-MONOSYNTH | DCO4 / DCO6 |
|---|---|---|
| `NUM_OSCILLATORS` | 3 | 8 (4 voices × 2) |
| `NUM_PW_CHANNELS` | `NUM_OSCILLATORS` = 3, via a guarded define | `NUM_VOICES_TOTAL` = 4 |
| PW index for osc *i* | `cal_pw_channel(i)` = *i* | `cal_pw_channel(i)` = *i* / 2 |
| `osc_has_pw(i)` | always true | `(i % 2) == 0` — even oscillators only |

Both are defined in each sketch's `globals.h`. **`NUM_PW_CHANNELS` must be defined before `FS.h`
is parsed** — `include_all.h` reaches `FS.h` well before `autotune.h`, so the
`#ifndef NUM_PW_CHANNELS` fallback inside `autotune.h` is too late to size the PW banks. DCO3
therefore repeats the guarded define in `globals.h`; the fallback then no-ops.

---

## 5. API

| Function | Role |
|---|---|
| `init_FS()` | **The only reader.** Mount, repair, create missing banks, unpack into RAM, then `precompute_pw_tracking_cache()` |
| `update_FS_voice(voiceN)` | Rewrite one oscillator's 176 B slice from `calibrationData[]` |
| `update_FS_PW_Channel(ch)` | Write a whole PW channel (18 B, all three points) |
| `update_FS_PWCenter(voiceN, v)` | One `u16` field inside `PWCal3Pt` |
| `update_FS_PW_High_Limit(voiceN, v)` | idem |
| `update_FS_PW_Low_Limit(voiceN, v)` | idem |
| `update_FS_AmpCompTopPair(oscIndex, v)` | Top valid pair index |
| `update_FS_ManualCalibrationOffset(oscIndex, v)` | `i8` manual trim |
| `update_FS_AmpComp440(oscIndex, v)` | `u16` 440 Hz anchor |
| `update_FS_AmpCompDutyOffset(oscIndex, v)` | `i16` duty trim |
| `precompute_pw_tracking_cache()` | Rebuild `pwTrackCache[]` from `PW_CAL_LIMITS` |
| `seed_fake_calibration_tables(force)` | Plausible defaults so a virgin board boots and plays |
| `write_fs_bank(name, data, size)` | Truncate/create and write a full bank — shared with bulk restore |

Update functions open `"r+"`, so the bank must already exist — `init_FS()` guarantees that.
Every write path ends by calling `init_FS()` again, which is idempotent.

`seed_fake_calibration_tables(false)` runs **before** `init_FS()` in `setup1()` and only creates
tables when missing. Debug command **30** forces an overwrite.

---

## 6. Host mirror

`DCO-CONTROL-PANEL` re-derives the same sizes from `ModelProfile` (`num_oscillators`,
`num_pw_channels` in `models.py`; encoders in `fileformats.py`). A change to a bank layout here
is a change there as well, or calibration backup files stop round-tripping.

> ⚠️ **The host must be updated for the six-bank layout.** A `.cal` file written against
> `PWCenter` / `PWHighLimit` / `PWLowLimit` no longer matches. The bulk / dump target ids are
> `PRESET_BULK_PW_3PT` = **2** (legacy alias `PRESET_BULK_PW_CENTER` = 2 retained) and
> `PRESET_BULK_AMP_COMP_TOP_PAIR` = **3**; id **4 is a hole**, almost certainly a retired PW
> bank — do not reuse it without checking `fileformats.py`.

---

## 7. Invariants — what must never change

1. **No header, magic or version byte.** Readers assume byte 0 is data.
2. **Little-endian, no padding.** Structs are read by pointer cast.
3. **`sizeof(PWCalLimits)` must stay 6** and `kPWCalPoints` 3, or every `PWCal3Pt` file on every
   board becomes unreadable.
4. **Readers take the leading `FS*BankSize` bytes**, never the file length.
5. **Bank sizes are derived independently** by firmware, host tool and bulk restore. Change one,
   change all three.
6. **Prototypes live in `FS.h`** — a shim gives Arduino's generator nothing.
7. **`NUM_PW_CHANNELS` before `FS.h`**, or the PW banks size wrong.
8. Retired bank names and bulk ids stay retired.

---

## 8. What changed

| Topic | Previous revision | Current |
|---|---|---|
| Bank count | **seven** | **six** |
| PW banks | `PWCenter`, `PWHighLimit`, `PWLowLimit`, one `u16` each | **`PWCal3Pt`** — one file, `3 × PWCalLimits` per channel |
| `FSPWBankSize` | 6 B / 8 B | **54 B / 72 B** |
| `AmpCompTopPair` | — | **New bank**, `u8` per oscillator |
| `PWCalLimits` struct | — | New — center / lowLimit / highLimit |
| `PW_CAL_LIMITS[][]` | — | New 2-D runtime array |
| `PWTrackCache` | — | New RAM cache, **engine-dependent shape** |
| `precompute_pw_tracking_cache()` | — | New, called from `init_FS()` |
| `update_FS_PW_Channel()` | — | New whole-channel writer |
| `update_FS_AmpCompTopPair()` | — | New |
| PW writer semantics | one file each | Three fields inside one file |
