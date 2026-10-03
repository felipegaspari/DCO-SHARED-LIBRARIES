# What a sketch has to provide

These headers are sketch fragments, not a library: they are compiled as part of the sketch's
single translation unit and they reach *back* into it for the board's topology. This page is the
contract — include order, the macros that select a board, the `.ino`-shim rule, and every symbol
the board must define.

> 🔴 **Corrected 2026-09-16.** `PROJECT_INSTRUMENT` is read in **four** files, not two. See
> [§1](#1-board-selection-project_instrument) and [§7](#7-what-changed).

Nothing here is board-specific by itself. Everything that differs between DCO3 and DCO6 is a count
(`NUM_*`), a compile-time gate (`ENABLE_*`), or an array the sketch owns.

---

## 1. Board selection: `PROJECT_INSTRUMENT`

`project_config.h` is a symlink at the root of each sketch folder
(`DCO6/project_config.h -> ../project_config.h`), so both boards see the same file name and a
different value:

| Value | Board |
|---|---|
| `3` | DCO3-MONOSYNTH |
| `4` | **DCO6** |

> ⚠️ **DCO6 is `PROJECT_INSTRUMENT == 4`.** The "6" is a revision name, not a voice count and not
> an instrument id. There is no value `6`. Every `== 4` gate below is the DCO6 gate.

**Four files read it**, and each must keep its gate:

| File | Gate | Purpose |
|---|---|---|
| `FS_impl.h` | `== 4`, at **three** points (line 134 decl, 211 call, 425 defn) | `ensure_pw_fs_banks()`, the PW bank repair. Must never run on DCO3, whose 6-byte PW bank the migration would treat as stale and overwrite. See [`CALIBRATION_STORAGE.md`](CALIBRATION_STORAGE.md) |
| `_shared/bench.h` (108) | `== 3` | DCO3-only profiler probes |
| **`_shared/autotune.h` (154)** | `defined(...) && == 3` | **DCO3-only autotune branch** |
| **`DCO6/settings.h` (298)** | `== 4` | **Engine defaults for this board** |

`DCO6/bench.h` (86) carries its own `== 3` gate as well — the sketch keeps a local copy of the
profiler alongside the shared one.

> `settings.h:287` has a **commented-out** `#if PROJECT_INSTRUMENT == 3` immediately above the
> live `== 4` block. It sits next to the duplicated `PW_SWEEP_MODE_DEFAULT` defines (297–311),
> where the value is set to `0` and then to `1` with the `#undef` commented out. That region
> emits a redefinition warning and its final value is ambiguous — read it carefully before
> editing.

Prefer a `NUM_*` or `ENABLE_*` macro over a new `PROJECT_INSTRUMENT` test. An instrument check is
right only when the difference is genuinely per-board and not expressible as a count.

---

## 2. Include order

`include_all.h` is the sketch's umbrella header and the one place that fixes the order. The parts
that matter:

```cpp
#include "globals.h"        // all NUM_* / ENABLE_* / pin maps / PW arrays

#include "FS.h"             // sizes chanLevelVoiceDataSize
#include "preset_store.h"
#include "noteList.h"
#include "amp_comp.h"       // sizes its arrays with chanLevelVoiceDataSize
// …
#include "autotune.h"       // last: needs amp_comp, PWM, noteList
```

Three ordering rules are load-bearing:

1. **`NUM_PW_CHANNELS` before `FS.h`.** `FS.h` sizes the PW banks with it. `include_all.h` reaches
   `FS.h` well before `autotune.h`, so the `#ifndef NUM_PW_CHANNELS` fallback inside `autotune.h`
   is far too late — it would size the banks from the default and then silently disagree with the
   rest of the build. DCO3 repeats the guarded define in `globals.h` for this reason; the fallback
   in `autotune.h` then no-ops.
2. **`FS.h` before `amp_comp.h`.** The dependency runs both ways: `amp_comp.h` sizes its arrays
   with `chanLevelVoiceDataSize` from `FS.h`, and `FS_impl.h` fills arrays that `amp_comp.h`
   declares.
3. **`FS.h` does not include `include_all.h`.** It is included *from* it. The `*_impl.h` files are
   the opposite: they start with `#include "../include_all.h"`, which resolves to the sketch's own
   copy when reached through `DCO6/_shared/`.

---

## 3. The `*_impl.h` and `.ino` shim rule

Four modules split declarations from definitions, and the definitions are reached through a
one-line `.ino` shim in the sketch rather than a normal include:

| Definitions | Shim | Declarations |
|---|---|---|
| `FS_impl.h` | `DCO6/FS.ino` | `FS.h` |
| `autotune_impl.h` | `DCO6/autotune.ino` | `autotune.h` |
| `autotune_search_impl.h` | `DCO6/autotune_search.ino` | `autotune.h` |
| `mcp4728_impl.h` | board `MCP4728.ino` | `mcp4728.h` |

> The MCP4728 row is **Mainboard-only**. The DCO does not define `ENABLE_MCP4728`, so neither
> header compiles to anything here. See [`MCP4728.md`](MCP4728.md).

```cpp
// DCO6/FS.h
#include "_shared/FS.h"
// DCO6/FS.ino
#include "_shared/FS_impl.h"
```

**Why shims and not includes.** arduino-cli merges the sketch's `.ino` files alphabetically into
one translation unit. Keeping these shim names is what preserves that order, and with it the
visibility of each file's `static` helpers to the one after it: `FS.ino` sorts first, so the FS
definitions land ahead of the autotune impls that call them, and `autotune_search.ino` sorts after
`autotune.ino`.

**The consequence.** Arduino's prototype generator only scans `.ino` files, and a one-line shim
gives it nothing. So:

- Every function callable from outside an `*_impl.h` needs a prototype written **by hand** in the
  matching declarations header.
- File-scope statics used before their definition are forward-declared at the top of each
  `*_impl.h`.

A function added to an `*_impl.h` and called from anywhere earlier will not compile until you add
that declaration yourself.

---

## 4. Required symbols

### From `globals.h`

| Symbol | Used by |
|---|---|
| `NUM_OSCILLATORS` (8), `NUM_VOICES_TOTAL` (4) | everything count-driven |
| `NUM_PW_CHANNELS` (4) | `FS.h` banks, `PWM.h`, PW calibration (**define before `FS.h`**) |
| `DIV_COUNTER`, `DIV_COUNTER_PW` | amp-comp and PW ranges. `DIV_COUNTER` aliases `RANGE_PWM_WRAP` in `project_config.h` |
| `DCO_calibration_pin` | the duty sense input (DCO3 GP6, DCO6 GP10) |
| `RANGE_*`, `PW_*` pin maps | `PWM.h`, calibration |
| `VOICE_TO_PIO` / `VOICE_TO_SM` | driving one oscillator during calibration |
| `kPwCenterDefault[NUM_PW_CHANNELS]` | fake seed, PW bank repair |
| `PW_CENTER[]`, `PW_LOW_LIMIT[]`, `PW_HIGH_LIMIT[]` | runtime PW state the FS loader fills |
| `ENABLE_FS_CALIBRATION` | gates everything after the `voiceTables` open |

> `globals.h` has two known rough edges. Line 201's `#error` omits `DCO_MCU_WEACT_RP2350` even
> though line 194 accepts it, so that MCU choice fails the guard it should pass. Lines 158–160
> still call GP20/21 the "Input UART" — that link goes to the **Mainboard**.

### From the sketch's own code

| Symbol | Contract |
|---|---|
| `voice_task_autotune()` | Drive one oscillator; mode 4 reads `calibrationFreqHz` |
| `start_voice_sms()` | Restart the PIO state machines after a calibration pass |
| `serialSendParam32()` + `PARAM_GAP_FROM_DCO` | Report the live duty error upstream |

### From other headers in this repo

`amp_comp.h` (`freq_to_amp_comp_array`, `ampCompArray`, `ampCompFrequencyHz` /
`ampCompFrequencyArray`, `ampCompTableSize`, `precompute_amp_comp_for_engine()`), `autotune.h`
(`calibrationData[]`, `manualCalibrationOffset[]`, `ampComp440[]`, `ampCompDutyOffset[]`,
`initManualAmpCompCalibrationVal[]` (`uint16_t` PWM counts scaled from wrap 14000),
`DCO_calibration_start_note`, `calibration_note_interval`, `ampCompLowestFreqVal`), `noteList.h`
(`sNotePitches[]`), and `PWM.h`.

### From the build

A LittleFS partition — `flash=4194304_524288` on both boards. Without it `init_FS()` cannot mount,
and neither calibration nor presets survive a reboot. What is on that partition and how full it
is: [`FILESYSTEM.md`](FILESYSTEM.md).

---

## 5. Note numbering

Calibration note numbers are **not** MIDI note numbers. `note_to_freq()` reads
`sNotePitches[n - 12]`, and `sNotePitches[0]` is `NOTE_C_1` (MIDI 0), so a note number here names
the pitch **one octave below** the MIDI note of the same number:

| Constant | Value | `note_to_freq()` |
|---|---|---|
| `manual_DCO_calibration_start_note` | 24 | 16.35 Hz (`NOTE_C0`) |
| `DCO_calibration_start_note` | 29 | 21.83 Hz (`NOTE_F0`) |
| `manual_cal_reference_note` | 81 | 440.00 Hz (`NOTE_A4`) |

The whole autotune path shares the convention — `voice_task_autotune()` looks up
`VOICE_NOTES[0] - 12` the same way — but code outside it does not, so a value crossing that
boundary needs the offset applied. Getting this wrong once had manual step 2 trimming at 220 Hz
while the panel said 440.

---

## 6. SET pins are not symmetric across oscillators

A contract that is easy to violate when adding PIO code: **only the even (saw / Osc A) state
machines have SET pins configured.** `frequency_sync_4_jumps()` calls
`sm_config_set_set_pins()`; `dco_triangle_init()` does **not**.

So every `pio_encode_set(pio_pins, x)` aimed at an **odd** state machine is a silent **no-op**.
Drive those pins with `pio_sm_set_pins_with_mask()`, or with
`pio_encode_nop() | pio_encode_sideset(1, level)` if it must stay inside the program.

---

## 7. What changed

| Topic | Previous revision | Current |
|---|---|---|
| `PROJECT_INSTRUMENT` readers | "only two places" | **four files** — adds `autotune.h:154` and `settings.h:298` |
| `FS_impl.h` gates | 1 | **3** (decl, call, defn) |
| Board name | DCO4-REBORN | **DCO6** — still value `4` |
| Shim paths | `DCO/*.ino` | `DCO6/*.ino` |
| MCP4728 shim | listed unqualified | marked **Mainboard-only** |
| `settings.h` hazards | — | §1 note: dead `== 3` block, duplicated `PW_SWEEP_MODE_DEFAULT` |
| `globals.h` hazards | — | §4 note: `#error` gap, stale "Input UART" comment |
| SET-pin asymmetry | — | **new §6** |
