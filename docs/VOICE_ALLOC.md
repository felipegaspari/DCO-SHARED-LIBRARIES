# voice_alloc.h

Voice allocation for a polyphonic or paraphonic board, and the mono held-key stack. One policy
value drives both halves of the same decision: in poly it picks which voice gets stolen when all
of them are busy, in mono it picks which held key sounds. This is **`PARAM_VOICE_ALLOC_MODE`
(27)** in [DCO-PROTOCOL](https://github.com/felipegaspari/DCO-PROTOCOL).

> 🔴 **Corrected 2026-09-16.** The ParamId is **27**, not 102 — **102 is
> `PARAM_CALIBRATION_MODE`**. Three **new allocation modes** (6, 7, 8) were also added. See
> [§8](#8-what-changed).

Include as `#include "_shared/voice_alloc.h"`; each sketch wraps it in a local
`voice_alloc_state.h` that fixes `MaxVoices` and instantiates the objects.

---

## 1. Modes

**Nine modes**, `VOICE_ALLOC_MODE_COUNT = 9`.

| `VoiceAllocMode` | Poly | Mono | Flavour |
|---|---|---|---|
| `0 VOICE_ALLOC_ROUND_ROBIN` | least recently used | last note | *(name says RR, behaviour is LRU)* |
| `1 VOICE_ALLOC_OLDEST` | oldest trigger | first note | Prophet-5 |
| `2 VOICE_ALLOC_QUIETEST` | lowest EnvVCA level | last note | Modern digital |
| `3 VOICE_ALLOC_QUIETEST_KEEP_LOW` | as 2, spares the lowest held note | low note | Protects the bassline |
| `4 VOICE_ALLOC_QUIETEST_KEEP_HIGH` | as 2, spares the highest held note | high note | Protects the melody |
| `5 VOICE_ALLOC_NO_STEAL` | drops the note-on | first note, later keys never sound | Polymoog |
| **`6 VOICE_ALLOC_FIRST_FREE`** | **first free slot, reset allocation** | — | **Juno / Jupiter** |
| **`7 VOICE_ALLOC_LOWEST_PITCH`** | **strict steal: kills the lowest note** | — | — |
| **`8 VOICE_ALLOC_HIGHEST_PITCH`** | **strict steal: kills the highest note** | — | — |

Modes 0–5 take an idle slot first, then the best release tail, and only steal a held note as a
last resort. Mode `5` refuses that last step and returns `VOICE_ALLOC_NONE`.

> **Modes 6–8 are "classic" strict policies.** 6 always restarts from the lowest free slot —
> the Juno behaviour where repeated notes cycle predictably rather than by recency. 7 and 8
> steal by **pitch** rather than by age or level, so the bass or the top line is sacrificed
> deliberately. Their mono behaviour is not annotated in the source; treat the mono column as
> unspecified until confirmed.

Mode `5` in mono is not the same as mode `1`. First-note priority keeps the later keys on the
stack, so they take over as earlier keys are released; mode `5` refuses them at push time, so
they never sound at all.

---

## 2. State ownership

The library owns only the allocation bookkeeping: per-voice state, trigger stamp, release stamp,
LRU order and its own copy of the sounding note. The sketch keeps its gate flags, note table and
ADSR edge flags, and mirrors every change in through `markOn()` / `markOff()`.

```
VOICE_IDLE → VOICE_HELD → VOICE_RELEASING
```

The step back to `IDLE` is **not written by anyone**: `alloc()` derives it from the envelope
level each time it runs, so there is no window in which one core frees a slot the other just
took.

On the DCO the allocator is **Core 0 only** — `note_on` / `note_off` / `voice_alloc` all live in
`midi.ino`, driven from `loop()`.

---

## 3. Level source

The quietest modes, and the "this release tail has finished" test, need a per-voice EnvVCA level
in Q15 (`0..32767`):

```cpp
voiceAlloc.begin(ADSR_VCA_Level_q15);   // or setLevelSource() later
```

Without a registered source the allocator estimates a tail from the release time, which the
sketch must keep current:

```cpp
voiceAlloc.setReleaseMs(ADSR_VCA_release);
```

That fallback exists for builds where nothing refreshes the level array — notably
**`ENABLE_MB_MOD_STREAM`**, where envelopes are computed on the Mainboard. That flag is
**off** in the DCO6 tree, so the level source is registered and the quietest modes work
normally.

Constants: `VOICE_ALLOC_Q15_ONE = 32767`, `VOICE_ALLOC_SILENT_Q15 = 64` (≈ −54 dB),
`VOICE_ALLOC_NONE = 0xFF`.

---

## 4. API

```cpp
template <uint8_t MaxVoices> class VoiceAllocator;  // 1..8 slots
```

| Call | Notes |
|---|---|
| `begin(levels_q15 = nullptr)` | Reset all slots to idle, rebuild LRU, register the level source. Also restores the default mode and voice count — **call it first** |
| `setMode(m)` / `mode()` | Out-of-range values ignored (`< VOICE_ALLOC_MODE_COUNT`) |
| `setVoiceCount(n)` / `voiceCount()` | Runtime `NUM_VOICES`, clamped to `MaxVoices` |
| `setLevelSource(p)` / `hasLevelSource()` | See §3 |
| `setReleaseMs(ms)` | Only read when there is no level source |
| `setSilenceThresholdQ15(q15)` | Default 64 |
| `findNote(note)` | Voice already carrying this note, including a release tail, else `VOICE_ALLOC_NONE` |
| `alloc(now_ms)` | The allocation. `VOICE_ALLOC_NONE` when mode 5 refuses |
| `markOn(v, note, now_ms)` | Held, freshly triggered, most recently used |
| `markOff(v, now_ms)` | Gate off, start tracking the tail |
| `regate(v, note, now_ms)` | Re-point a sounding voice at a new note without restarting envelopes |

---

## 5. SRAM placement

```cpp
#define VOICE_ALLOC_SRAM_HOT 1
```

Set by each sketch's `voice_alloc_state.h` **before** including the library. With it on,
`alloc()` / `markOn()` / `markOff()` are placed in `.time_critical`, and the header emits a
`#pragma message` announcing which way it compiled — useful when a build behaves differently
than expected. See [`MEMORY.md`](../../DCO6/docs/MEMORY.md).

---

## 6. Mono stack

`MonoNoteStack<Depth>` — depth **8** on the DCO.

| Call | Notes |
|---|---|
| `push(note)` | Re-strikes to the top; drops the oldest when full. Returns `false` when mode 5 denies the key |
| `remove(note)` | Ignored if the note is not held |
| `pick()` | The sounding pitch for the current mode |
| `clear()` | Called from `setVoiceMode()` when entering mono, so held notes do not leak across mode switches |

On note-off with the stack non-empty, a **changed** winner calls `regate()` and pulses the porta
flag **without** re-triggering envelopes; an unchanged winner is held silently.

---

## 7. Per-board instantiation

| Board | `MaxVoices` | Wrapper |
|---|---|---|
| DCO6 | `NUM_VOICES_TOTAL` = 4 | `voice_alloc_state.h` — declares `voiceAlloc` and `monoStack` |
| DCO3-MONOSYNTH | 1 | Same header, mono collapses |

`VOICES[]` and `VOICE_NOTES[]` stay in the sketch's `globals.h` because the voice task and
autotune read them; `VOICES[]` is just the gate flag.

---

## 8. What changed

| Topic | Previous revision | Current |
|---|---|---|
| ParamId | 102 | **27** — 102 is `PARAM_CALIBRATION_MODE` |
| Mode count | 6 | **9** (`VOICE_ALLOC_MODE_COUNT`) |
| Modes 6–8 | — | `FIRST_FREE`, `LOWEST_PITCH`, `HIGHEST_PITCH` |
| `regate()` | not documented | Listed — used by the mono re-pick path |
| `VOICE_ALLOC_SRAM_HOT` | not documented | §5 |
| Core ownership | unstated | Core 0 only on the DCO |
