# What to adopt, and in what order

Everything identified across the debugging and research so far, sorted by
whether it is a bug, an enabler, or a nice-to-have — and filtered through one
question, because the box is going to grow more personalities (USB, WiFi radio,
S/PDIF) with different sample rates and bit depths:

> **Does this improvement make the next source harder to add?**

Three ways an improvement can lay a rock in the way, and each item below is
checked against them:

1. **It hardcodes a rate or a depth.** 44.1 kHz is what Bluetooth gives us.
   S/PDIF brings 48 and 96, USB brings whatever the host picks. Anything sized
   in *frames* rather than *time* silently changes meaning when the rate does.
2. **It assumes Bluetooth.** Anything that reaches into the run loop, the radio,
   or BTstack from code a future source will also need.
3. **It turns a peripheral off globally.** Every power measure below is a
   statement about what *this* mode needs. As a global `#define` it is a trap
   the fourth personality springs.

Tiers are ordered by what blocks what, not by size.

## Status

Steps 1–4 of the suggested order are in, plus a stability audit (0.6) that
also brought in the watchdog half of 1.5. Line numbers in the item text refer
to the tree the list was written against, before the fixes.

| Item | State | Commit |
|---|---|---|
| 0.1 SBC frame size bound | **Done** | `80be9f2` |
| 0.2 Ring buffer overflows counted and reported | **Done** | `f0d7820` |
| 0.3 SBC ring headroom, asserted | **Done** | `4a0b803` |
| Tier 3 `-Wall -Wextra`, git build stamp | **Done** | `b860410` |
| 1.4 DMA IRQ and bus priority | **Done** | `86b623a` |
| 1.3 Rate-change contract | **Done** | `6e9acaf` |
| 1.2 Buffers sized in time | **Done** | `f9ebacc` |
| `PAB_STDIO` linked UART stdio into every build (found on the way, not in the list below) | **Done** | `952d688` |
| 0.4 AVDTP delay report: value, timing, tracking (found later) | **Done** | `9e76e01`…`c37cfa9` |
| 0.5 Codec configuration buffer on the stack (found later) | **Done** | `f42bc52` |
| 0.6 Stability audit (found later) | **Done** | `64eaa42`…`80cf4bc` |
| 0.7 Bug check by running the code (found later) | **Done** | `1bca3a9`…`5889fed` |
| USB sound card, steps 0–E of [`USB_DAC_PLAN.md`](USB_DAC_PLAN.md) (new personality) | **Done**, not on hardware | `c3c2bbe`…`1ba1021` |
| 1.1 Mode descriptor | Open — next | |
| 1.5 Watchdog | **Done** (in 0.6) | `e94cf18`, `80cf4bc` |
| 1.5 Fault record, last-known-good mode | Open — after 1.1 | |
| 1.6 Display off the audio thread | Not needed yet: `display.c` draws once at boot, before audio runs. Open for anything drawn while it plays | |
| Tier 3 `PAB_MODES` | Open | |
| Measurement, then Tier 2 | Open — Tier 2 waits on 1.1 and the numbers | |

Everything above builds warning-free against Pico SDK 2.1.1 and 1.5.1, each
commit on its own. None of it has been on hardware yet: the first thing to
check on the bench is an SBC XQ (dual channel) stream, which 0.1 should turn
from a crash into working audio, and the `I2S : ... Hz ... ppm` line at stream
start. For 0.6: pair a new phone while another streams (no noise burst from
the flash write, `late refills` may count), pause a source until it closes the
stream and resume, and disconnect from the phone and reconnect at once. For
0.7: suspend a stream in a loud passage (take a phone call) and resume it - no
click, no scrap of the old audio - and turn the phone's volume to 0.

The USB sound card rows were built against SDK 2.1.1 only, in the usb, uart and
none console variants, and checked with host tests and closed-loop simulations
rather than hardware. Its bench checks are listed per step in
[`USB_DAC_PLAN.md`](USB_DAC_PLAN.md); first among them: Bluetooth mode with the
USB console still boots (the vendored USB stack must leave the USB interrupt
alone), the device enumerates as "PAB", and the once-a-second `queue ...
feedback ... ppm` line holds still on Linux and Windows.

---

## Tier 0 — These are bugs

### 0.1 SBC frames can overflow the stack (`src/a2dp.c`)

The live one. `_sbc_frame_size` is computed from the received packet:

```c
// a2dp.c:449
_sbc_frame_size = packet_length / sbc_header.num_frames;
```

and then used, unbounded, to fill a fixed stack buffer:

```c
// a2dp.c:64,165-166
#define MAX_SBC_FRAME_SIZE 120
uint8_t sbc_frame[MAX_SBC_FRAME_SIZE];
btstack_ring_buffer_read(&_sbc_frame_ring_buffer, sbc_frame, _sbc_frame_size, &bytes_read);
```

120 bytes is only enough for **joint stereo**. The SBC frame length for 8
subbands and 16 blocks is `4 + 8 + ceil((8 + 16*bitpool)/8)` joint, but
`4 + 8 + ceil(16*2*bitpool/8)` dual-channel:

| Configuration | bitpool | Frame bytes |
|---|---|---|
| Joint stereo | 53 | 119 — fits |
| Dual channel (SBC XQ) | 38 | 164 — **overflows** |
| Dual channel | 53 | 224 — **overflows** |

`_sbc_capabilities` advertises `0xFF, 0xFF, 2, 53` (`a2dp.c:88`), which offers
every channel mode including dual channel, so a compliant source may negotiate
any of these. This is exactly the SBC XQ failure — right channel only, then the
controller crashes. The same bug is in BTstack's own `a2dp_sink_demo.c`, which
is where it came from.

**Fix, in three parts** — the constant alone is not enough, because the size
comes off the wire:

```c
#define MAX_SBC_FRAME_SIZE 224          // dual channel, 16 blocks, bitpool 53

// at a2dp.c:449, before anything uses it
unsigned frame_size = packet_length / sbc_header.num_frames;
if (frame_size == 0 || frame_size > MAX_SBC_FRAME_SIZE) return;   // drop it
_sbc_frame_size = frame_size;
```

and re-derive the bound from the negotiated configuration at
`AVDTP_SUBEVENT_..._SBC_CONFIGURATION` time rather than trusting the constant,
so raising the advertised bitpool later cannot quietly re-break it.

Fixing this **also unlocks SBC XQ**, which is the cheapest audio-quality
improvement available and needs no protocol work.

> **Adopted** (`80be9f2`). `MAX_SBC_FRAME_SIZE` is now derived from
> `ADVERTISED_MAX_BITPOOL` for the dual channel worst case (224), so the
> capabilities and the limit cannot drift apart; the per-packet size is
> checked before use; and the negotiated configuration is checked against the
> limit when it arrives. (The name `SBC_MAX_BITPOOL` is taken by BTstack's SBC
> decoder.)

*Future-proofing:* none of this is Bluetooth-specific in spirit — it is the
general rule that a frame size taken from an input is a bound to check, not a
number to trust. The same applies to USB isochronous packet lengths and S/PDIF
block sizes.

### 0.2 Two ring buffer overflows are discarded silently

```c
// a2dp.c:137 and a2dp.c:450
int status = btstack_ring_buffer_write(...);
// if (status) { printf(...); }     <- commented out
```

Both are the `-Wextra` warnings the build reports. They are not cosmetic: when
the ring buffer is full the write **fails and the audio is dropped**, with
nothing said. That is a candidate stutter source that has been invisible the
whole time we were chasing stutter.

Handle the status: count the drops, expose the counter alongside
`audio_out_underruns()`, and print it throttled. Two counters that distinguish
*source too slow* (underrun) from *source too fast / buffer too small* (overflow)
turn the next stutter report into a five-minute diagnosis instead of a week.

> **Adopted** (`f0d7820`). SBC frames dropped, PCM frames dropped and SBC
> frames rejected by 0.1 are counted, exposed as `a2dp_sink_*()` and printed
> at most once a second as `A2DP  Sink : frames dropped: ...`.

### 0.3 The SBC frame store has almost no headroom

```c
// a2dp.c:105
uint8_t _sbc_frame_storage[(OPTIMAL_FRAMES_MAX + ADDITIONAL_FRAMES) * MAX_SBC_FRAME_SIZE];
```

50 frames of storage with `OPTIMAL_FRAMES_MAX` at 40 — a burst past the target
depth hits 0.2 immediately. And note the sizing multiplies by
`MAX_SBC_FRAME_SIZE`: raising that to 224 grows this from 6000 to 11200 bytes
(fine, there is 264 KB), but the *frame count* stays 50 only if the arithmetic
is kept honest. Assert it rather than hoping.

> **Adopted** (`4a0b803`). `ADDITIONAL_FRAMES` is 30, BTstack's own value, and
> a static assertion requires room for the target depth plus one maximal
> packet (15 frames) of the largest frame. The old value fails it. The ring is
> 15.7 KB. Since 0.6 (`f59b815`) it is sized by bytes per sample rather than
> by frame count, 26.2 KB: the depth it is held at is in time, and short
> frames cost more bytes per sample.

---

### 0.4 The delay report put sound ~45 ms ahead of the picture

Added after the list was written. PAB advertises AVDTP Delay Reporting, so a
source that honours it (Android 9+, Android/Google/Fire TV, iOS 8.2+, Linux
with PipeWire) holds its video back by what the sink reports. Three things were
wrong with what it reported:

- **The value.** It added the four I2S buffers on top of the 30 SBC frames
  playback waits for, but those buffers are filled *from* the same frames: 133.5
  ms reported against ~90 ms real at 44.1 kHz. Sound ahead of picture is the
  direction viewers notice first, and ITU-R BT.1359 puts the threshold at 45 ms.
- **The timing.** One report, after START. Sink stacks send it in the configured
  state, before OPEN; Android (behind a flag) waits up to 2 s for it there, an
  ESP-IDF source 5 s. It was also sent whether or not the source had switched
  Delay Reporting on.
- **Never updated.** The resampler leaves the ring anywhere in 20–40 frames, so
  the real latency wanders across ~50 ms with clock drift and after dropouts.

> **Adopted** (`9e76e01`, `938f8dd`, `bc1e60b`, `e611144`, plus review fixes
> `44efbc2`, `46ab771`, `2bd9f74`, `f893ae5`, `ae4294e`, `c37cfa9`). The first report is an estimate of
> what is actually queued (90.0 ms at 44.1 kHz, 84.1 at 48), sent in the
> configured state when the source configures us and at STREAM_ESTABLISHED when
> BTstack configures the source, and only if the source switched Delay
> Reporting on. While playing, the real latency of each packet is measured
> (SBC frames ahead of it, decoded audio, and `audio_out_queued_frames()`),
> averaged over a second, and re-reported when it moves by 5 ms, at most once a
> second. Reports are clamped to 101–1000 ms: Android 9 discards 100 ms or less.
> Three BTstack behaviours are worked around: it never switches Delay Reporting
> on when it configures the source itself, a RECONFIGURE clears the bit, and a
> configuration that fails before the accept leaves its state on the endpoint
> for the next source. A
> rejected report no longer leaves BTstack's A2DP layer deaf to START. The log
> shows `latency estimate`, `latency measured` and `delay report` lines.
>
> Samsung, LG, Roku and Apple TV: no evidence either way that they act on the
> report. Their manual A/V-sync settings remain the fallback.

### 0.5 The codec configuration buffer lived on the stack

Also found later. `a2dp_sink_begin()` passed a 4-byte local array to
`a2dp_sink_create_stream_endpoint()`, which keeps the pointer (`a2dp_sink.c:116`)
and copies every SET_CONFIGURATION into it long after setup has returned — 4
bytes into whatever frame of the run loop's call chain sat there.

> **Adopted** (`f42bc52`): the buffer is static, as in BTstack's own demo.

### 0.6 Stability audit

Also found later, in a pass over everything that can stop the box or the sound:
the code paths, the RP2040 datasheet and errata, and the Pico SDK and BTstack
sources of both supported SDKs with their issue trackers and change history. Each fix
is its own commit, with the evidence in its message. Logic that can be run off
the chip was checked on the host: the DMA chain in a cycle model, the A2DP
state machine in a simulator driving the real BTstack sources of both SDKs,
the SBC paths with BTstack's real decoder and resampler.

| Found | Effect | Fix | Commit |
|---|---|---|---|
| A re-triggered DMA channel reloads its count, not its read address. A refill IRQ more than one buffer (11.6 ms) late — every flash write holds IRQs off for 1-400 ms, and pairing writes a link key — let the chain play whatever RAM follows the buffer | Full-scale noise burst on pairing, a TLV bank swap or a mode switch | Each data channel chains through a control channel that first aims it at silence; a late IRQ leaves it there and counts a `late refill` | `64eaa42`, `6f211b4` |
| USB stdio waits up to 500 ms for a terminal that holds the port without reading | Half-second freeze of BTstack and the refill: a dropout | `PICO_STDIO_USB_STDOUT_TIMEOUT_US` 10 ms | `155b2dd` |
| Mono SBC: BTstack's decoder always outputs stereo, the resampler was set to one channel | Half of every mono frame was stale stack memory | Resampler always two channels | `0ecc88d` |
| A source raising its bitpool can complete two decoded frames in one call; the PCM ring held one | A click on every upward bitpool step (PipeWire adapts) | Room for two frames | `ee69d6a` |
| The jitter buffer counted SBC frames; with 4 blocks × 4 subbands a frame is 16 samples, not 128 | 7-14 ms of buffer against 11.6 ms refills: holes | Counted in 128-sample frames | `356994b` |
| ...and the SBC ring was sized in frames: dual channel 4×4 needs 488 bytes per 128 samples | Ring full below the resampler's band; packets refused | Sized by worst bytes per sample, 26.2 KB | `f59b815` |
| Reboot on every STREAM_RELEASED (joba-1), which also fires on a source going idle or switching codec with its link up | Source left on a dead link until supervision timeout: "couldn't connect" | Reboot once the last ACL link has gone, if a stream ever ran | `8705e2c` |
| ...and on SDK 1.5.1 BTstack then never announced a stream reopened on that link | Silence after resume or codec switch (1.5.1 only) | Config process moved on to W4_OPEN at the new SET_CONFIGURATION | `c89a7dc` |
| Page scan stayed on while streaming | A second phone could page in mid-stream, costing airtime and possibly a flash write | Not discoverable or connectable while a source holds A2DP signaling | `51326bd`, `eb62cdf` |
| The mode switch blinked with `sleep_ms()` from a BTstack timer, which runs in an IRQ | Debug builds panicked on the first mode switch | `busy_wait_ms()` | `e02deb3` |
| `panic()`, HardFault and a controller that never comes up all ended in a hang until power-cycled | Box dead until unplugged | Watchdog, see 1.5 | `e94cf18`, `80cf4bc` |
| A controller hardware error makes BTstack power-cycle its transport, leave its state OFF without an event and not reinitialise | Speaker unreachable, watchdog still fed | Watchdog fed only while `hci_get_state()` is WORKING | `80cf4bc` |
| SSP worked on BTstack's defaults; BTstack 1.8.2 (SDK 2.3) turns auto accept off | New pairings would hang after an SDK upgrade | Set explicitly | `325b795` |
| Deepest stack path ~2.45 KB against a 2 KB stack | Fault the moment stack guards or a scratch user appear | `PICO_STACK_SIZE` 4 KB, all of SCRATCH_Y | `fbb587a` |
| SDK 1.5.1's CYW43 gSPI driver can end a write on the first PIO stall (raspberrypi/pico-sdk#2206) | Corrupt radio traffic, mostly during firmware download | CMake warns below 2.1.1 | `1bd4f72` |

Checked and left alone: flash access during an erase, which the DMA refill
never needs (its IRQ handler and data are in RAM, checked in the disassembly),
and the `cyw43 buffer overflow` panic in the SDK's shared bus code, which the
watchdog now turns into a restart.

### 0.7 Bug check by running the code

Another pass, this time with the code running instead of being read. The built
images ran in an RP2040 emulator (rp2040js, with a model of the USB controller
and a scripted host). The Bluetooth sources, unmodified, ran on a PC on the real
BTstack with the address and undefined behaviour sanitizers, connected to an
emulated phone (Bumble); what reached the DAC was recorded and measured. Nothing
here has been on hardware either.

| Found | Effect | Fix | Commit |
|---|---|---|---|
| The vendored USB stack took any receive error for an unplug and reset itself to address 0 | One damaged packet and the sound card is silent until replugged | Error interrupts off, as in TinyUSB; the host repeats | `1bca3a9` |
| ...and handled a new SETUP packet before the end of the previous request, when both were waiting | Requests stalled, or a volume change applied stale bytes, up to full volume | Finished buffers first | `a9537c8` |
| ...and followed a NULL pointer when asked for an endpoint that does not exist | None seen; it read the boot ROM | Checked | `fb48cea` |
| A bus reset or SET_CONFIGURATION left the sound card on its old alternate setting | Wrong answer to GET_INTERFACE, an underrun counted where there was none | Back to 0, through the stack's own hook | `1aac8eb` |
| Packets still on their way when the source pauses were queued | A scrap of the old audio during the pause or at the resume, which then had no prebuffer | Dropped while paused | `5f69e09` |
| Room for two decoded frames is not enough when the source more than doubles its bitpool | A click at each such step | Room for the most one read can complete, 12 | `fbb778b` |
| AVRCP volume 0 was the scale's first step, -42 dB | Audible with the phone's slider at the bottom | 0 is silence | `08b5218` |
| A pause did not reset the SBC decoder, and BTstack's reset does not clear its filters | A click as loud as the old audio at every resume; after a bitpool change 4 ms of garbage at full scale | Reset with the queues, first 72 samples muted | `c9e5542` |
| BTstack's decoder refuses every normal frame after one with less audio in it | One damaged frame can silence the speaker until the source disconnects | Decoder started over when it is fed without giving any audio | `fe6bd2b` |
| `i2s_get_freq()` in the vendored I2S library had no `return` | None: the firmware only uses the library's PIO programs | Added | `5889fed` |

Checked and left alone: the drift correction at 48 kHz. The closest divider the
PIO has makes the DAC clock 64 ppm fast there (-12 ppm at 44.1 kHz), so with most
sources the queue sinks to the lower edge of its band and is held there by
stretching about 2 % of the time, with 14 kHz some 2 dB down while that runs. Some
streams are there from the start, because a start leaves the queue two to three
output buffers short of `START_FRAMES` and a buffer is 4.35 frames at 48 kHz: up
to a quarter of their first five seconds is stretched. Starting at 33 frames
(13-21 ms more latency) or lowering the edge to 17 (5-15 ms less reserve against
dropouts) only puts it off by a few minutes. An interpolator better than the
linear one would end it.

---

## Tier 1 — Structural. Do these before the next personality, not after

These are the items that decide whether Tier 2 is safe.

### 1.1 Give each mode a capability descriptor

**This is the single most important item in the document,** because six of the
remaining improvements are only safe once it exists.

Every power measure below is a claim about which peripherals a mode needs. As a
global setting, each one is a landmine for a mode that does not exist yet: gate
`CLK_SYS_USBCTRL` for the Bluetooth sink and the USB sound card boots dead;
hold SPI in reset and a future S/PDIF front end using SPI silently fails.

So `app_mode` should carry, per mode, what that mode needs:

```c
typedef struct {
    const char * name;
    uint32_t     wake_en0, wake_en1;    // peripherals to keep clocked
    uint32_t     sleep_en0, sleep_en1;
    uint32_t     keep_out_of_reset;     // RESETS bits
    bool         needs_usb, needs_radio, needs_adc;
    uint32_t     preferred_sys_clk_hz;  // 0 = SDK default
} app_mode_config_t;
```

Then one function applies the profile at boot, and adding a personality means
adding a row — not auditing every power measure in the tree. Without this,
Tier 2 makes further development *more* fragile, which is precisely what must
not happen.

> **`preferred_sys_clk_hz` has a first customer.** The USB sound card never
> brings the radio up, so in that mode alone `clk_sys` could run at a multiple
> of the audio master clock, as upstream `usb_sound_card_hires` does, and the
> PIO divider would become an integer: no fractional jitter on BCLK. The
> Bluetooth sink cannot, because the CYW43 bus is clocked from `clk_sys` too.

### 1.2 `audio_out`: size buffers in time, not frames

```c
// audio_out.c:87,90,112
#define PICO_AUDIO_I2S_BUFFER_FRAMES 512
#define BUFFER_WORDS (PICO_AUDIO_I2S_BUFFER_FRAMES * 2)
static int32_t audio_buffer[PICO_AUDIO_I2S_NUM_BUFFERS][BUFFER_WORDS];
```

`audio_out.h` asks callers to service "at least twice per buffer period", so the
budget is half a buffer — and 512 frames is a different length of time at every
rate:

| Sample rate | One buffer | Service budget | vs. the 5 ms tick |
|---|---|---|---|
| 44 100 Hz | 11.61 ms | 5.80 ms | holds, 14% margin |
| 48 000 Hz | 10.67 ms | 5.33 ms | holds, 6% margin |
| 96 000 Hz | 5.33 ms | 2.67 ms | **misses** |
| 192 000 Hz | 2.67 ms | 1.33 ms | **misses badly** |

The buffer depth you tuned for movie latency changes meaning the moment a source
picks a different rate. That is a dropout that will appear the first time S/PDIF
or USB runs hi-res, and it will look exactly like the stutter we already spent a
week on.

Size the allocation for the worst case (highest supported rate × target latency)
and set the *used* length per rate in `audio_out_set_sample_rate()`. Report the
service deadline through the existing `audio_out_frames_per_buffer()` so callers
can pick their own timer interval instead of hardcoding 5 ms.

This is rock number one, and it is already in the tree.

> **Adopted** (`f9ebacc`). `PICO_AUDIO_I2S_BUFFER_US` (11610, still exactly 512
> frames at 44.1 kHz) replaces `_BUFFER_FRAMES`, which is now an `#error`.
> Buffers are allocated for `PICO_AUDIO_I2S_MAX_SAMPLE_RATE` (96 kHz, ~45 KB)
> and rates above it are refused. `audio_out_service_interval_ms()` gives the
> deadline, and the Bluetooth sink polls at it. Every rate from 16 to 96 kHz
> now gets 11.6 ms buffers, 46 ms of latency and a 5 ms interval.

### 1.3 `audio_out`: validate and document the rate-change contract

`audio_out_set_sample_rate()` accepts anything and returns nothing. It is called
from `btstack_audio_pico_i2s.c:131` — currently before the stream starts, which
is safe, but nothing in the API says so, and a USB host that changes rate
mid-stream will call it while the DMA is running.

Give it a return value, a documented "stop → reprogram → start" contract, and a
check that the PIO divider is achievable and how far off it lands. The divider
is `clk_sys / (rate * 128)` in 16.8 fixed point, so the error is worth reporting
rather than discovering by ear.

*Note:* `_sbc_capabilities` already advertises 16 and 32 kHz. Those paths have
never been exercised.

> **Adopted** (`6e9acaf`). Returns `bool`; refuses a change mid-stream or a
> rate the divider cannot reach; discards audio queued for the old rate; and
> computes the 16.8 divider itself, rounded rather than truncated — 44.1 kHz
> goes from +165 ppm to −12 ppm. The achieved rate and error are printed.

### 1.4 DMA IRQ priority and bus priority

Two lines, no design implications, and they harden every future source that uses
`audio_out`:

```c
irq_set_priority(DMA_IRQ_0, PICO_HIGHEST_IRQ_PRIORITY);   // audio_out.c, near :221
bus_ctrl_hw->priority = BUSCTRL_BUS_PRIORITY_DMA_R_BITS | BUSCTRL_BUS_PRIORITY_DMA_W_BITS;
```

The refill IRQ currently ranks equal with the CYW43 background IRQ, and DMA
ranks below the processors on the bus. Neither is what you want for an audio
path that must not miss a buffer boundary.

> **Adopted** (`86b623a`). Confirmed nothing else uses `DMA_IRQ_0` — the CYW43
> bus polls its DMA. Uses `hardware/structs/bus_ctrl.h` / `bus_ctrl_hw`, the
> spelling SDK 1.5 and 2.x share.

### 1.5 Hard fault handler and a real watchdog

> **Watchdog adopted** in 0.6 (`e94cf18`, `80cf4bc`). 8 s, short of the
> RP2040-E1 ceiling of ~8.3 s. In Bluetooth mode it is armed before the radio
> comes up and fed from a BTstack timer every 250 ms, only while HCI reports
> WORKING or is still coming up within 20 s of boot, so a fault, a panic, a
> wedged run loop and a dead controller all end in a restart. The BOOTSEL
> blink and USB sound card mode feed it themselves. `watchdog_hw->scratch[0]`
> still carries the mode. **Still open:** recording where a fault died, and
> booting into the last-known-good mode — that waits on 1.1.

Today a fault hangs silently and the only watchdog use is the mode-switch
reboot. With four personalities, a fault handler that records where it died in a
scratch register and reboots into the last-known-good mode is worth more than
any single feature.

Three interactions to respect: the watchdog must be fed across the BOOTSEL blink
(~1.8 s of blocking in `mode_button.c`); the fault handler must not clobber
`watchdog_hw->scratch[0]`, which carries the mode; and **once there is an I2C
bus, every transfer needs a timeout**. A slave holding SDA low makes
`i2c_write_blocking()` hang forever, which under a watchdog is a reboot loop
rather than a hang. Use `i2c_write_timeout_us()` (`hardware_i2c/i2c.h:280`)
throughout — there is no reason to ever call the blocking form.

### 1.6 A display on the audio thread is a dropout

Not previously in this list, and the biggest thing the OLED brings. A 128&times;64
SSD1306 full-frame update is 1024 bytes of GDDRAM plus address and control —
about 1026 bytes, and every I2C byte costs 9 bit periods with its ACK:

| Transfer | 400 kHz | 1 MHz (FM+) |
|---|---|---|
| Full frame (1026 B) | 23.1 ms | 9.2 ms |
| One page (130 B) | 2.9 ms | 1.2 ms |

Against the audio ring, which was `4 × 512` frames when this was written:

| Sample rate | Ring depth | Full frame at 400 kHz |
|---|---|---|
| 44 100 Hz | 46.4 ms | eats half the ring in one call |
| 48 000 Hz | 42.7 ms | eats half the ring |
| 96 000 Hz | 21.3 ms | **exceeds the whole ring** |

Since 1.2 the ring is 46.4 ms at every rate, so the 96 kHz row is gone — but
half the ring per call is still half the ring, and the service deadline is
5.8 ms, a quarter of one full-frame write. So one `i2c_write_blocking()` of a
full frame from the run loop stalls `audio_out_service()` *and* BTstack for
23 ms, and survives only on the ring's margin. It also makes 0.2 more likely — 23 ms of
blocked run loop is 23 ms of A2DP packets arriving into a ring nobody is
draining, and that overflow is currently silent.

**Three things, and none of them is exotic:**

- **DMA the transfer.** `i2c_get_dreq()` (`hardware_i2c/i2c.h:458`) exists; the
  CPU then blocks for none of it. Put the completion on `DMA_IRQ_1` or poll it —
  *not* `DMA_IRQ_0`, which 1.4 raises to `PICO_HIGHEST_IRQ_PRIORITY` for audio.
- **Update one page per tick.** The SSD1306's 8 pages of 128 bytes mean a whole
  frame spreads over 8 service ticks — 40 ms, imperceptible for a UI.
- **Only redraw what changed.** A volume readout is a dozen bytes, not 1024.

Run the bus at 1 MHz while you are at it; the RP2040 supports Fast-mode Plus and
`i2c_init()` returns the baud it actually achieved.

*Rocks:* this is the same rule as 1.2 in a different costume — anything that
blocks the loop must be measured against the ring in **time**. 1.2 fixed the
ring's depth in time; the blocking budget is `audio_out_service_interval_ms()`,
not whatever 44.1 kHz happened to allow.

---

## Tier 2 — Power. Safe only once 1.1 exists

Ordered by return per unit of risk. Nothing here should be adopted as a global
setting; each is a row in the mode descriptor.

### 2.1 Peripheral clock gating — best value, no timing risk

The RP2040 implements exactly the clock gating the ARM low-power guidance asks
for, in hardware, and the SDK never touches it:

```
CLOCKS_WAKE_EN0/1_RESET  = 0xffffffff     // gates while running
CLOCKS_SLEEP_EN0/1_RESET = 0xffffffff     // takes over when all cores sleep
```

Everything is on: `CLK_ADC_ADC`, `CLK_SYS_ADC`, `CLK_RTC_RTC`, `CLK_SYS_RTC`,
`CLK_SYS_I2C0/1`, `CLK_SYS_SPI0/1`, `CLK_PERI_SPI0/1`, `CLK_SYS_PWM`,
`CLK_SYS_JTAG`, `CLK_SYS_UART0/1`, `CLK_PERI_UART0/1`, `CLK_SYS_USBCTRL`,
`CLK_USB_USBCTRL`. The Bluetooth sink uses none of them **today**.

> **The USB sound card needs two of them.** `CLK_SYS_USBCTRL` and
> `CLK_USB_USBCTRL`, with PLL_USB behind `clk_usb`, are on the keep list in that
> mode and only there. Another argument for 1.1: the mode exists now.

> **The I2C display and encoder change this.** `CLK_SYS_I2C0` moves to the keep
> list the moment the OLED lands, and 2.2 must leave I2C0 out of reset. This is
> Rock 3 landing within a day of the list being written, which is the argument
> for 1.1 rather than against gating: as a descriptor row it is one line, as a
> global `#define` it is a silent dead bus.

`SLEEP_EN` is live for us because core1 is parked in the bootrom's WFE loop and
therefore counts as asleep, and the run loop genuinely reaches `__wfe`
(`btstack_run_loop_async_context` → `sem_acquire_block_until` →
`lock_core.h:177` → `best_effort_wfe_or_timeout`).

It cannot change a single timing relationship in the audio path, which is why it
goes first. Honest bound: RP2040 has no per-peripheral *power* gating, so this
saves dynamic clock-tree power — expect hundreds of µA, not milliamps.

**Keep clocked regardless:** PIO0 (the CYW43 bus), PIO1 (I2S), DMA, XIP, TIMER,
WATCHDOG, ROM, SIO, PADS, IO, BUSFABRIC, BUSCTRL, both PLLs, XOSC, RESETS, PSM.

### 2.2 Stop un-resetting every peripheral at boot

`runtime_init_post_clock_resets()` (`pico_runtime_init/runtime_init.c:148-152`)
is `__weak` and calls `unreset_block_mask_wait_blocking(RESETS_RESET_BITS)` —
bringing every peripheral out of reset, including several that early init
deliberately left in reset at `runtime_init.c:73-86`. Overridable via
`PICO_RUNTIME_SKIP_POST_CLOCK_RESETS`.

Composes with 2.1: reset stops a block being *used*, gating stops its clock tree
toggling. Per-mode, from the descriptor.

### 2.3 Stop the clocks nothing uses

`runtime_init_clocks.c:108-133` configures, unconditionally:

- `clk_usb` = 48 MHz
- `clk_adc` = PLL_USB / 1 = **48 MHz** — for an ADC this project never reads
- `clk_rtc` = 46.875 kHz — for an RTC this project never reads

The temperature sensor itself is off (`ADC.CS.TS_EN` resets to 0), but the ADC
block is clocked at 48 MHz for nothing.

`clk_usb` and PLL_USB can only go when `PAB_STDIO != usb` *and* the mode is not
the USB sound card — squarely a descriptor decision. Keep PLL_USB if 2.5 is ever
revisited, since it is the glitchless park source.

### 2.4 Pad hygiene on the I2S pins — and the rate trap in it

GP18/20/21 switch continuously with their input receivers still enabled
(PADS_BANK0 resets to `0x56`: IE=1, PDE=1, 4 mA drive).

```c
gpio_set_input_enabled(pin, false);                          // always right
gpio_set_drive_strength(pin, GPIO_DRIVE_STRENGTH_2MA);       // current and EMI
gpio_set_slew_rate(pin, GPIO_SLEW_RATE_SLOW);                // rate-dependent!
```

The first two are unconditionally good. **Slow slew is not.** BCLK is 2.8 MHz at
44.1 kHz but 6.1 MHz at 96 kHz and 12.3 MHz at 192 kHz; slow slew that cleans up
edges at 44.1 will round them off at hi-res. Either make it conditional on the
configured rate inside `audio_out_set_sample_rate()`, or leave slew alone. Do
not set it once at init and forget — that is rock number two.

Unused pins are already held by their pull-downs, so there is no shoot-through
to fix there.

Two scope rules, both of which an I2C bus and a rotary encoder would otherwise
break:

- **`gpio_set_input_enabled(pin, false)` applies to the I2S output pins only.**
  I2C is bidirectional — the driver reads SDA back for the ACK — and encoder
  pins are inputs. Disabling their input buffers kills both silently.
- **Order matters.** `gpio_set_function()` sets `IE=1` and clears `OD`
  (`hardware_gpio/gpio.c:42-45`), so pad tweaks applied *before* `i2c_init()`
  are wiped, and applied *after* on I2C pins they break the bus. Touch pads only
  after the pin's own init, and only for pins you own.

### 2.5 Dynamic / hybrid `clk_sys` scaling — **defer, and here is why**

Technically possible, and the mechanism is clean: switch `clk_sys` between the
already-locked PLL_SYS (125 MHz) and PLL_USB (48 MHz) through the glitchless
mux, avoiding the relock window that makes `set_sys_clock_pll()` unusable here
(it parks on PLL_USB and calls `pll_init`, so BCLK runs at 48/125 of nominal for
tens of µs — audible). `CYW43_PIO_CLOCK_DIV_DYNAMIC` and
`cyw43_set_pio_clock_divisor()` exist for exactly this and are off by default.

**But this is the item that most directly violates the brief.** On RP2040 the
PIO block has no clock mux — it runs from `clk_sys`, full stop. So `clk_sys` is
shared by the I2S output, the CYW43 bus, and *every future PIO-based source*: a
S/PDIF receiver's recovery PIO, a USB feedback path's timing. **And I2C** —
"I2C is a synchronous design that runs from clk_sys" (`hardware_i2c/i2c.c:64`),
so the display's baud rate moves with it too. Three subsystems, not two. Making `clk_sys`
mutable means every one of those has to re-derive its dividers correctly, at the
right moment, forever. It converts a constant into an invariant that four
subsystems must jointly maintain.

Against unmeasured payoff on the smaller half of the power budget. **Do not
adopt.** If it is ever revisited, the useful split is not fast-vs-slow while
streaming — the load is constant there — but *idle vs streaming*: park at 48 MHz
and 0.95 V when no stream is open. Revisit only after 2.6 says the core is worth
attacking at all.

---

## Tier 3 — Cheap, do them while touching the files anyway

- **`-Wall -Wextra`.** Currently off; turning it on surfaces exactly the two
  real bugs in 0.2 and nothing else. That is a good ratio. **Adopted**
  (`b860410`), for `src/` only — the SDK's INTERFACE libraries compile into the
  same target. Confirmed: the old `a2dp.c` warns at :137 and :450 and nowhere
  else. It caught a missing declaration in 1.2 before it was ever committed.
- **Git hash in the build.** Two rounds of debugging in this project were spent
  testing a binary that did not contain the fix. A hash printed at boot ends
  that class of problem permanently. **Adopted** (`b860410`): `git describe
  --dirty`, regenerated on every build, printed at boot and embedded as binary
  info, so `picotool info picow-a2dp.uf2` answers the question before flashing.
- **`PAB_MODES` build option** — compile out personalities you are not shipping.
  Matters more with four modes than with two.

---

## Measure before spending more on power

Two numbers, both cheap, and they decide whether Tier 2 is worth the effort at
all. I have been giving you estimates:

1. **Core duty cycle while streaming.** Accumulate `time_us_64()` deltas around
   the WFE in the run loop. If the core already idles 80% of the time, clock
   gating is the whole prize and scaling is worth nothing.
2. **The RP2040 / CYW43 split.** Board current with the radio never brought up
   vs. streaming. If the radio dominates — which I expect — everything in Tier 2
   is fighting for the smaller half, and the leverage is on the radio side:
   making sure the source actually AVDTP-suspends when paused instead of
   streaming silence, which costs continuous radio time and is invisible from
   here.

For reference, `nhasbun/pico_power_saving` measures ~5.5 mA underclocked to
15.3 MHz at 0.90 V and ~2 mA in deep sleep — on a plain Pico with no radio and
nothing to do. Those are not our numbers.

---

## Considered and rejected

| | Why not |
|---|---|
| Deep sleep / DORMANT | Stops XOSC. Kills the CYW43 bus, the service timer and the I2S clock. Not usable while streaming. |
| Sleep-on-exit (`SCR.SLEEPONEXIT`) | The design is a run loop, not interrupt-only. SBC decode and `audio_out_service()` run in thread context. |
| "Race to sleep" | Assumes leakage comparable to dynamic power. At 40 nm LP and these clocks, dynamic dominates. The load is constant anyway — no burstiness to race through. |
| Force SMPS PWM (`WL_GPIO1`) | Trades power *away* for lower supply ripple. Worth knowing it exists — the buck defaults to PFM, the efficient mode — but it is the wrong direction here. |
| LE Audio / LC3 | CYW43439 is BT 5.2 without Isochronous Channels. The hardware cannot. |
| AAC | Licensing, and BTstack ships no AAC decoder. Fixing 0.1 to unlock SBC XQ gets most of the quality for none of the trouble. |
| Pico 2 W | Same CYW43439 radio, so no Bluetooth gain. The M33 and 520 KB SRAM would help decode headroom, but nothing here is currently CPU-bound. |

---

## Suggested order

1. **0.1, 0.2, 0.3** — bugs, independent of everything else, and 0.1 gets you
   SBC XQ. One commit each so a regression bisects cleanly.
2. **Tier 3 `-Wall -Wextra` and the build stamp** — same sitting, they support
   everything after.
3. **1.4** — two lines, hardens the audio path for every future source.
4. **1.2 and 1.3** — the rate-agility work. Before the next personality, not
   after; retrofitting time-based buffering across four sources is far worse
   than doing it across one.
5. **1.1** — the mode descriptor. Nothing in Tier 2 lands safely before this.
6. **1.5** — fault handler and watchdog, once the descriptor exists to say what
   a safe mode is.
6b. **1.6** — before the display draws anything real, not after it starts
   glitching the audio.
7. **Measure** (both numbers).
8. **2.1**, then **2.2**, **2.3**, **2.4** — each behind its own flag, so board
   current can be bisected against them one at a time.
9. **2.5** — only if the measurement says the core is where the power is.

Steps 1–3 are worth doing whatever else happens. Step 4 is the one with a
deadline: it gets more expensive with every personality added.
