# Preset storage

The 256-slot preset store on the DCO board, and the host protocol that reads and writes both
presets and calibration. This is a **shared contract**, not shared code: `preset_store.h` /
`preset_store.ino` live in each sketch, but the record format, the chunk addressing and every wire
command below are the same on DCO3-MONOSYNTH and DCO6. Most functions in the two files are
byte-identical.

Change anything here and both boards plus the host codec must change together.

> 🔴 **Corrected 2026-09-16.** Three structural changes: the persistable filter moved into the
> **shared protocol** as an explicit list, the calibration bank targets were **renumbered with a
> gap at 4**, and the RAM cache is **half size on RP2040**. See [§8](#8-what-changed).

Related pages:

- [`FILESYSTEM.md`](FILESYSTEM.md) — the LittleFS partition both halves share.
- [`CALIBRATION_STORAGE.md`](CALIBRATION_STORAGE.md) — the **six** calibration banks.
- Per-board deltas: `DCO6/docs/PRESET_STORE.md` (see [§7](#7-per-board-deltas)).

Host UI is `DCO-CONTROL-PANEL` (model-aware, shared by both projects).

---

## 1. What is in a preset

| Domain | How it is captured |
|---|---|
| Persistable `'p'` ParamIds | `update_parameters()` → `preset_shadow_capture()` keeps `presetParamShadow[]` + a set-bitmap |
| EnvVCA / EnvVCF / EnvDCO times (`'a'`/`'b'`/`'c'`) | Read from the ADSR globals at save time |
| Filter block (`'d'`) | `CUTOFF`, `RESONANCE`, `ADSR2toVCF`, `LFO2toVCF` |
| Name | Last `'q'` frame, 16 chars, copied verbatim into the record |

**Not in a preset:** calibration tables, autotune / store-cal pulses, `PARAM_DEBUG_COMMAND`, PIO
pulse length, Character diagnostic jitters, and the other DCO-local bench ids.

### The filter is now shared and explicit

`preset_param_is_persistable()` in `preset_store.h` is a **one-line forwarder**:

```cpp
static inline bool preset_param_is_persistable(uint8_t id) {
  return param_is_persistable(id);
}
```

`param_is_persistable()` lives in **`params_def.h`** (DCO-PROTOCOL) and does a **linear scan over
an explicit `PERSISTABLE_PARAMS[]` array**:

```cpp
static inline bool param_is_persistable(uint8_t id) {
  for (size_t i = 0; i < NUM_PERSISTABLE_PARAMS; ++i)
    if (static_cast<uint8_t>(PERSISTABLE_PARAMS[i]) == id) return true;
  return false;
}
```

Three consequences, all of them departures from the previous design:

1. **It is no longer per-board.** The old note that "DCO3 adds the sub-oscillator range 90-99"
   is obsolete — there is one list, in the shared protocol, and both boards get it.
2. **It is an allow-list of named ids, not excluded ranges.** A new ParamId is **not persistable
   until you add it to `PERSISTABLE_PARAMS[]`**. This is the single most common reason a new
   parameter "saves but does not come back". The old range-exclusion description (150-160,
   170-173 …) no longer describes the code.
3. **It is O(n) per call**, on the `update_parameters()` path. Fine at current sizes, but it is a
   linear scan, not a bitmap test — worth knowing before adding hundreds of ids.

`preset_shadow_capture()` also carries one side effect that is easy to miss: capturing
`PARAM_OSC1_PULSE_ENABLE` additionally writes the live `pulseWaveOn` global.

Values are captured, not read back from hardware, so a preset saves what was last commanded even
for a parameter whose effect is smoothed or deferred.

> ⚠️ **Two paths carry the same ADSR data.** The `'a'`/`'b'`/`'c'` blocks write the ADSR globals
> **without** going through `preset_shadow_capture()`, while the discrete ParamIds **226–237** do
> capture. A patch edited through one path and saved can therefore store something different from
> what is sounding. Decide which path is authoritative before relying on either.

---

## 2. Slot addressing

256 slots are packed **4 records per chunk file**, `pb00` … `pb63`:

```
chunk  = slot >> 2
offset = (slot & 3) * 598
```

An all-zero record fails the `0xA5` magic check and reads back as an unused slot, so a freshly
created chunk needs no separate "empty" marker. Why four per file, and how the in-place write
stays inside one LittleFS block, is in [`FILESYSTEM.md`](FILESYSTEM.md).

`pstLast` (1 byte) holds the last saved or loaded slot for boot recall.

### The RAM cache is MCU-dependent

```cpp
extern uint8_t presetStoreRAM[PRESET_RAM_SLOTS][PRESET_RECORD_SIZE];
```

| MCU | `PRESET_RAM_SLOTS` | `PRESET_RAM_CHUNK_COUNT` | RAM |
|---|---:|---:|---:|
| **RP2350** | **256** | 64 | **153,088 B** |
| **RP2040** | **128** | 32 | **76,544 B** |

This is the **largest single allocation in the firmware** — bigger than the amp-comp LUT. On
RP2040 only the **lower 128 slots are cached**; the upper half still exists on flash and still
loads, but not from RAM. Budget accordingly before adding any large array. See
[`MEMORY.md`](../../DCO6/docs/MEMORY.md).

---

## 3. The record: 598 bytes, little-endian

`PRESET_RECORD_SIZE = 598`, `PRESET_MAGIC = 0xA5`, `PRESET_VERSION = 1`, chunk file = 4 × 598 =
**2392 B**.

| Offset | Size | Field |
|---:|---:|---|
| 0 | 1 | Magic `0xA5` |
| 1 | 1 | Version `1` |
| 2 | 16 | Name, ASCII, zero-padded |
| 18 | 32 | Param set-bitmap — bit *id* set means that ParamId was captured |
| 50 | 512 | 256 × `int16` ParamId values |
| 562 | 32 | 16 × `uint16` block fields |
| 594 | 4 | CRC32 over bytes `[0 .. 594)` |
| | **598** | `PRESET_RECORD_SIZE` |

The bitmap is what makes a record forward-compatible: a slot saved by an older firmware simply has
bits clear for ids it never knew, and on load those parameters keep their current value instead of
being zeroed.

> 🚨 **The params area is a flat 256-entry array indexed by ParamId, so ids must never be
> renumbered — and there is evidence that some were.** Several ids appear shifted by **+3**
> relative to the previous documentation (Dist 52/53 → **58/59**, filter mode 54 → **60**, OSC3
> 87–89 → **90–92**, mod-matrix slots 60–83 → **63–86**). If that shift is real rather than a
> documentation error, **every preset saved before it loads its values into the wrong
> parameters**, silently and with a valid CRC. Verify with `gen_midi_map.py --check` against a
> frozen map before trusting any older bank file. This is unresolved.

The 256-entry array is also why ids are **structurally capped at 255**, matching
`PARAM_ROUTER_JUMP_SIZE 256` and `update_parameters(uint8_t)`.

**Block field order** (wire / exp domain for A, D, R):

```
0-3    EnvVCA  A D S R          ('a')
4-7    EnvVCF  A D S R          ('b')
8-11   EnvDCO  A D S R          ('c' → ADSR1_*)
12-15  CUTOFF RESONANCE ADSR2toVCF LFO2toVCF   ('d')
```

On load, only bitmap-set persistable params are replayed through `update_parameters()`; the blocks
write globals plus dirty flags. Which blocks are also mirrored to the Serial2 peer is
board-specific.

CRC32 is the IEEE / zlib-compatible polynomial, computed by `preset_crc32()` from a 16-entry
nibble table, and it is streamable (seed `0xFFFFFFFF`, update per chunk, final xor) so the same
routine serves the record, dumps and bulk commits.

---

## 4. Host ↔ board protocol

### Commands (host or panel → DCO, slim inner frames)

| Path | Meaning |
|---|---|
| `'p'` `PARAM_PRESET_SAVE` = slot | Snapshot live state → chunk file, update `pstLast` |
| `'p'` `PARAM_PRESET_LOAD` = slot | Recall slot (also MIDI PC + Bank Select, §5) |
| `'p'` `PARAM_PRESET_DUMP` = −1 | Directory listing (`[pdir]` lines) |
| `'p'` `PARAM_PRESET_DUMP` = 0..255 | Hex dump of that slot's record |
| `'p'` `PARAM_CAL_DUMP` = 0 or −1 | Dump **all six** calibration banks |
| `'p'` `PARAM_CAL_DUMP` = 1,2,3,5,6,7 | Dump one bank (`CAL_DUMP_*`) |
| `'q'` | 16-char name, sent before SAVE (board stores `presetName[16]`) |
| `'B'` | Bulk chunk: `[target][slot][offset:u16 LE][32 data]` → staging RAM |
| `'C'` | Bulk commit: `[target][slot][size:u16 LE][crc32 LE]` → verify + LittleFS write |

> Take the **ParamId values from `params_def.h`**, not from this page. The save/load/dump/cal ids
> are in the renumbering-suspect region described in §3.

`SERIAL_INNER_MAX_PAYLOAD` is **36** on the DCO (`Serial.h`), which is exactly what `'B'` needs:
1 + 1 + 2 + 32 (`PRESET_BULK_CHUNK_DATA = 32`). A bulk preset commit still writes one 598-byte
record — the host protocol does not know about chunks; the board maps `slot` into the right chunk
and offset itself.

`PRESET_BULK_STAGING_SIZE` is **1440** on this board, sized to the largest bulk target, which is
the `voiceTables` bank (1408 B) rather than the preset record.

### Bulk targets — 🔴 **4 is a gap**

`PresetBulkTarget`, the first payload byte of `'B'` and `'C'`:

| | Target | File |
|---:|---|---|
| 0 | `PRESET_BULK_PRESET` | one preset slot record |
| 1 | `PRESET_BULK_VOICE_TABLES` | `voiceTables` |
| **2** | **`PRESET_BULK_PW_3PT`** | **`PWCal3Pt`** — all three PW points |
| **3** | **`PRESET_BULK_AMP_COMP_TOP_PAIR`** | **`AmpCompTopPair`** |
| **4** | — | ❌ **unused** |
| 5 | `PRESET_BULK_MANUAL_OFFSET` | `ManualOffset` |
| 6 | `PRESET_BULK_AMP_COMP_440` | `AmpComp440` |
| 7 | `PRESET_BULK_AMP_COMP_DUTY` | `AmpCompDutyOffset` |

The old `PWCenter` / `PWHighLimit` / `PWLowLimit` targets (2/3/4) are gone. Id **4 was left
vacant** rather than closing the range, so the remaining ids keep their historic values.
`PRESET_BULK_PW_CENTER` survives as a **legacy alias for 2** — it compiles, but it now means the
whole 3-point bank, not a centre-only bank.

> **Never derive a bulk target or `CAL_DUMP_*` selector from a loop index.** Iterate the enum.

`CAL_DUMP_*` mirrors the same numbering exactly, including the hole:
`ALL=0, VOICE_TABLES=1, PW_3PT=2, AMP_COMP_TOP_PAIR=3, MANUAL_OFFSET=5, AMP_COMP_440=6,
AMP_COMP_DUTY=7`. A calibration commit calls the shared `write_fs_bank()` and then `init_FS()` to
reload, plus an amp-comp precompute for `voiceTables`.

**Calibration dump sizes are clamped, not raw file sizes.** `dump_fs_file()` always sends the
compile-time bank size (`FSBankSize` / `FSPWBankSize` / `FSAmpCompTopPairBankSize` /
`FSManualOffsetBankSize` / `FSAmpComp440BankSize` / `FSAmpCompDutyOffsetBankSize`, per target) —
the same leading bytes `init_FS()` reads at boot, never the LittleFS file's actual length. A cal
file on flash can be longer (a leftover from a build with a different `NUM_OSCILLATORS`); the
extra trailing bytes are unused and are not sent. A file *shorter* than expected aborts the dump
with `reason=short`. On the host, `fileformats.decode_cal_table()` truncates an over-length
payload with a warning and raises on under-length.

### Directory sync (`'N'`/`'O'`/`'L'`)

The Input board has no filesystem. It keeps a RAM-only `presetDir[256][16]` name cache and refills
it from the DCO, whose slots are the system-wide source of truth:

| Path | Direction | Payload | Meaning |
|---|---|---|---|
| `'N'` | Input → DCO | 1 unused/padding byte | "Send me the whole directory" |
| `'O'` | DCO → Input | `[slot:u8][name:16]` | One entry; 256 per `'N'`, blank name = unused slot |
| `'L'` | DCO → Input | `[slot:u8]` | "I just finished loading this slot" |

On this board those frames are **relayed by the Mainboard**, which is a pure relay: each of
`'N'`/`'O'`/`'L'` must appear in the right table in `MAINBOARD-CONTROLLER/Serial.ino`
(`inputSerial8Commands[]` or `mainSerial2Commands[]`) or it is dropped silently.

`'N'`'s payload is 1 byte, not 0, even though the byte carries no information:
`serial_parser_dispatch()` / `serial_parser_process_byte()` treat `payload_len == 0` as
"unregistered command" in both RAW and COBS framing, so a true zero-length frame can never
dispatch.

`preset_store_send_directory_to_mb()` answers `'N'`: open each of the 64 chunk files once, read
the four record heads for their names, emit four `'O'` frames per chunk — 64 opens for 256 slots.
A record head that fails the magic check is sent as an all-zero name, and the function returns
immediately if Serial2 TX is not ready (a USB-only bench with no peer attached). It runs once per
Input boot or browse-mode entry, never per encoder tick.

`preset_store_dir_push_task()` is the paced alternative, called from `loop()`, for when the link
cannot absorb 256 frames in one burst.

`serial_send_preset_loaded_to_mb()` fires `'L'` once at the end of every successful
`preset_store_load()`, so the panel follows the DCO's actual current slot even for loads it did
not trigger — boot recall, MIDI program change, or a host command. It is a notification, not an
acknowledgement; there is no retry.

These three frames are the panel's path. The host never uses them: it asks with `'p'`
`PARAM_PRESET_DUMP` = −1 and reads the `[pdir]` text instead.

### Answers (DCO → host, plain USB CDC text)

```
[pdir] begin
[pdir] slot=005 name="BassPluck"
[pdir] end count=1

[dump] begin target=preset slot=5 size=598
[dump] d 0000 A501...
[dump] end target=preset crc=XXXXXXXX

[dump] begin target=voiceTables size=1408
...
[dump] err target=ManualOffset reason=missing|open|short

[preset] saved slot=3 name="MyName          "
[preset] loaded slot=3 name="MyName          "
[preset] err slot=4 reason=empty|corrupt|open|write|seek|nospace

[bulk] ok target=preset slot=9
[bulk] ok target=PWCal3Pt
[bulk] err target=preset reason=crc|size|record|open|write|seek|nospace|target
```

Answers are structured text rather than binary so the same stream is both host-parseable and
readable in a serial monitor. `size=` on a `voiceTables` dump is that board's `FSBankSize` —
**1408** here, 528 on DCO3.

---

## 5. Recall paths

| Trigger | Code path |
|---|---|
| MIDI Bank Select + Program Change | CC 0 or 32 latches `midiPresetBank` (0/1); PC → `preset_store_load(bank*128 + program)` |
| `'p'` preset-load id | `apply_param_preset_load()` → `preset_store_load()` |
| Boot | `preset_store_boot_task()` from `loop()` after `PRESET_BOOT_RECALL_MS`, once, if `pstLast` exists and `!calibrationFlag` |

All of them end in `preset_store_load()`, so all of them emit `'L'` towards Input.

MIDI Program Change alone addresses slots 0..127 (bank 0); a nonzero CC 0 or CC 32 selects bank 1
(slots 128..255). Either bank CC is accepted for controller compatibility — there are only two
banks.

`preset_store_boot_task()` is an inline guard triple: `presetBootPending`, then
`millis() < PRESET_BOOT_RECALL_MS`, then clear the flag and call `preset_store_boot_recall()`.
Boot recall is deferred so both cores and the peer links are up before parameters start moving,
and it is skipped entirely while `calibrationFlag` is set so a calibration run is never disturbed
by a patch load. With no `pstLast`, firmware defaults stay. Recall needs a successful 1-byte read:
**slot 255 is a valid value and there is no `0xFF` "empty" sentinel.**

Everything runs on **Core 0** (serial / MIDI / boot one-shot). Flash writes briefly stall the
other core, exactly as the calibration FS writers do.

---

## 6. Host file formats

`DCO-CONTROL-PANEL/fileformats.py` writes tagged JSON so the three kinds cannot be mixed up.
`<model>` is the active profile key from `models.py`:

| `"format"` | Contents |
|---|---|
| `<model>-patch` | One slot: `name`, `params`, `blocks` (linear ADSR fader domain) |
| `<model>-bank` | A whole 256-slot bank (`version`, `current`, `slots`) |
| `<model>-cal` | Decoded tables: `amp_comp`, `pw_cal_3pt`, `amp_comp_top_pair`, `manual_offset`, `amp_comp_440`, `amp_comp_duty` |

The cal key list follows the bank layout, so a host built against the old
`pw_center` / `pw_high_limit` / `pw_low_limit` keys will not decode current dumps.

Patch and bank files share one param numbering across both synths, so either model's file loads
anywhere — parameters the other synth lacks fall back to defaults through
`presets.normalize_bank()`. **Calibration files are strictly per-model**, because the table sizes
follow the oscillator and PW channel counts.

The host ↔ MCU record codec converts ADSR A/D/R between the UI's linear fader domain and the exp
wire domain (`lin_to_exp` / `exp_to_lin`).

> ⚠️ The MIDI-facing envelope range is **0..4095**, not 0..25000. 25000 is the ceiling of the
> exponential curve, not the input domain — an earlier revision of this page conflated the two.

---

## 7. Per-board deltas

| | DCO3-MONOSYNTH | **DCO6** |
|---|---|---|
| `PRESET_BULK_STAGING_SIZE` | 640 (record 598 > `voiceTables` 528) | **1440** (`voiceTables` 1408 > record 598) |
| `PRESET_RAM_SLOTS` | — | **256 (RP2350) / 128 (RP2040)** |
| Extra persistable range | — (**now one shared list**) | — |
| Serial2 peer | Input, directly | STM32 Mainboard, which relays to Input |
| Command tables | One LUT serves USB and Serial2 | **Two 9-row LUTs**: `mainboardSerialCommands[]` and `usbSerialCommands[]` |
| `'B'`/`'C'` reachable on | Both links | USB only |

> The second DCO6 table is **`usbSerialCommands[]`**. There is no `inputSerialCommands[]` — that
> name appears in older docs and does not exist in the code.

Full detail, including the relay topology and load-time block mirroring, is in
`DCO6/docs/PRESET_STORE.md`.

---

## 8. What changed

| Topic | Previous revision | Current |
|---|---|---|
| Persistable filter | Per-board range exclusions in `preset_store.h`; DCO3 added 90-99 | **Shared `PERSISTABLE_PARAMS[]` allow-list in `params_def.h`**, linear scan, same on both boards |
| Bulk targets 2/3/4 | `PWCenter` / `PWHighLimit` / `PWLowLimit` | **2 = `PW_3PT`, 3 = `AMP_COMP_TOP_PAIR`, 4 = gap** |
| `CAL_DUMP` range | 1..7 contiguous | 1,2,3,**5**,6,7 |
| Cal bank count | seven | **six** |
| `PRESET_RAM_SLOTS` | not documented | **256 / 128 by MCU**, largest allocation in the firmware |
| `preset_store_dir_push_task()` | not documented | §4, the paced directory push |
| `pulseWaveOn` side effect | not documented | §1 |
| Host cal keys | `pw_center`, `pw_high_limit`, `pw_low_limit` | `pw_cal_3pt`, `amp_comp_top_pair` |
| ADSR domain | "0..25000" | **0..4095**; 25000 is the curve ceiling |
| Board name | DCO4-REBORN, `dco4-*` | DCO6 (`PROJECT_INSTRUMENT == 4`) |
