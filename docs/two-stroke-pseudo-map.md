# Two-stroke pseudo-MAP implementation notes

This document records the current hardware-independent core and the integration
requirements for issue #166. It is an engineering note, not a claim that the
feature is ready to run on an engine.

## Intended signal

For a two-stroke crankcase pressure cycle, acquire two readings from the
existing MAP sensor:

1. At 0 degrees ATDC (TDC), the expected low-pressure point.
2. At approximately 140 degrees ATDC, the expected high-pressure point.

The virtual MAP ADC value is:

`pseudoMapAdc = (mapAdcAt140 - mapAdcAtTDC) * multiplier`

The result is clamped to the 10-bit ADC range (0..1023). The existing MAP
calibration can then translate that synthetic ADC value into the configured
MAP units. This assumes the multiplier is defined in raw ADC-delta units;
that assumption should be confirmed with the feature requester before exposing
the setting in TunerStudio.

The later TPS-versus-RPM Alpha-N/VE switchover proposal in the issue thread is
a separate feature and is not included here.

## Hardware-independent core

`speeduino/src/controllers/sensors/pseudo_map.h` contains:

- Crank-angle normalization relative to the configured trigger angle.
- Conversion of angular distance into a delay using the measured 360-degree
  revolution time.
- Exact-angle/immediate-event handling.
- A scheduler state machine that permits only one outstanding sample event.
- TDC/140-degree pair validation and multiplier/saturation arithmetic.
- Acquisition reset when the decoder no longer reports a usable revolution
  time.

The core intentionally does not call Arduino APIs, read ADC hardware, or own a
timer. It is suitable for deterministic unit tests and a board-specific driver.

## Firmware integration contract

A future hardware adapter must:

1. Be enabled only for two-stroke operation; four-stroke behavior must remain
   unchanged.
2. Use a crank-synchronous one-shot timer with resolution and jitter suitable
   for the intended RPM range. The existing 1 kHz sensor polling callback is
   not a substitute for crank-angle timing.
3. Read the MAP ADC at the scheduled event without doing blocking work in a
   timing-critical interrupt. A buffered ADC path or a carefully validated
   board-specific conversion is required.
4. Cancel pending events and clear partial sample pairs on decoder sync loss,
   engine stop, decoder rebuild, or loss of a valid revolution-time estimate.
5. Publish only completed, validated pairs.
6. Feed the synthetic ADC into the existing MAP conversion/history path while
   preserving EMAP behavior and MAP acceleration-enrichment timing.
7. Keep the physical MAP path as the default for four-stroke engines and as a
   fallback when pseudo-MAP is disabled or acquisition is invalid.

## Timer allocation findings

The official STM32 board implementation already assigns timers to idle,
one-millisecond scheduling, fan/boost/VVT, injector, and ignition scheduling.
Timer 5 is conditionally used for additional injector channels. The Bluepill
F103 configuration has fewer timers and reuses Timer 4 for the millisecond
scheduler. Consequently, this change must not silently claim a timer that is
only free on one MCU or one channel configuration.

A timer adapter needs an explicit board/MCU capability decision and compile
coverage for every supported target. The hardware-independent core now provides
`nextTimerInterval()` so an adapter using a narrow counter can split a long delay
into bounded intervals without truncating the requested deadline. This helper
only performs the arithmetic: the adapter must preserve the remaining delay
across interrupts, handle cancellation/sync loss, and verify actual timer tick
frequency and interrupt latency. The present branch does not yet contain such
an adapter.

## Narrow STM32F4 timer candidate (not yet implemented)

The repository has two STM32F4 build targets whose MCU families are covered
by ST reference manual RM0090: `black_F407VE` (STM32F407) and
`FCR_Micro_F4` (STM32F429). RM0090 documents TIM6 as a 16-bit basic
up-counter with a programmable prescaler and update interrupt/DMA generation.
It is separate from TIM7 and does not require an output-compare channel.
The official board source currently instantiates TIM1 through TIM5 and
TIM11/TIM7 for existing engine functions; it does not instantiate a TIM6
object. A repository source search also found no explicit TIM6 or DAC use.

This makes TIM6 a plausible *candidate* for a board-specific one-shot timer
on those F407/F429 targets, not a generally available timer and not proof that
the implementation is safe. The ST reference manual notes that TIM6 is
internally connected to the DAC trigger path, so any board-level DAC use must
be excluded before claiming it. TIM6 is not available on every STM32 MCU used
by Speeduino; in particular, this candidate must not be enabled for the
F401/F411 or F103 targets based only on the shared STM32duino core.

TIM6 is a 16-bit timer. A microsecond time base therefore cannot represent
every low-RPM wait in one interval. An adapter would need a tested long-delay
strategy (for example, coarse prescaling or bounded chained intervals) while
preserving the final crank-angle deadline. The interrupt must only initiate a
validated ADC acquisition or latch an already-running conversion; it must not
perform a blocking `analogRead()` without a separate latency/ISR-safety proof.

Primary hardware reference: ST RM0090, sections 20.1–20.2, “Basic timers
(TIM6 and TIM7)”:
https://www.st.com/resource/en/reference_manual/DM00031020.pdf

## STM32F407 ADC acquisition assessment

The current Speeduino ADC path is not suitable for direct use from a crank-angle
timer ISR:

- On STM32, `initialiseADC()` only selects a 10-bit result resolution. It does
  not configure a free-running MAP conversion or a DMA/interrupt completion path.
- The normal MAP reader calls `readMAPSensor()`, which falls through to
  `readAnalogPin()` unless the AVR-only `ANALOG_ISR` path is compiled. That
  helper performs two consecutive `analogRead()` calls.
- The existing `ANALOG_ISR` implementation is AVR-specific: it uses
  `ADC_vect`, AVR ADC registers, and an AVR channel scan. It cannot be reused
  on STM32F407.
- The board source uses the STM32duino core and the firmware does not currently
  own a dedicated ADC1 conversion/DMA pipeline for MAP.

Therefore the timer interrupt must not call `readMAPSensor()` or
`analogRead()`. A valid implementation needs a separately configured,
board-specific ADC conversion path with explicit ownership of ADC instance,
channel, sample time, resolution, and any DMA/IRQ resources. It must also
preserve normal MAP, EMAP, TPS, and other analog sensor conversions. The
conversion-complete handler should only capture the result and set a
publication flag; MAP history and calibration updates belong in the main-loop
context.

### Proposed F407 adapter sequence (design only)

1. Confirm the selected MAP pin maps to an ADC1 channel on the exact
   BlackF407VE board variant and that no other firmware feature or core
   service owns the proposed ADC/DMA resources.
2. Configure one-shot ADC conversion outside the timer ISR, or keep ADC
   converting continuously and latch a timestamped sample at the crank event.
   The latter must quantify sample age and phase error; it is not equivalent
   to starting a conversion at the event.
3. Use TIM6 update interrupts only to advance the bounded delay and signal the
   acquisition request. Do not access MAP globals or run calibration/history
   processing in that interrupt.
4. Capture the ADC result through a completion callback/IRQ and transfer it
   to the main loop using a reviewed atomic handoff.
5. On sync loss, decoder rebuild, or cancellation, disable the pending TIM6
   event and invalidate any in-flight ADC result before accepting another pair.
6. Integrate the completed pseudo-MAP value at the same point as the normal
   MAP ADC reading, with explicit precedence so the 1 kHz polling path cannot
   overwrite a valid pseudo-MAP sample.

No hardware adapter is enabled by this branch yet. In particular, the precise
STM32duino ADC API and callback ownership must be checked against the pinned
STM32 core version before writing HAL calls. This avoids introducing an ADC
resource conflict or relying on an unverified ISR-safe `analogRead()`.

## Configuration and compatibility

The existing two-bit MAP sampling field already uses all four encodings, and
the packed configuration page layout must continue matching the TunerStudio
INI and EEPROM representation. In `config2`, the engine-cycle selector
(`strokes`) shares its packed byte with `mapSample`, injector type, and
cylinder count. The fuel algorithm selector is in a separate packed byte.
Neither byte has an unused bit that can safely be claimed without changing
the documented configuration format.

The current `config2` layout also contains the existing MAP calibration
bounds (`mapMin` and `mapMax`), which must remain the calibration applied to
the virtual ADC value. They are not suitable storage for the multiplier:
changing their meaning would break ordinary MAP calibration and existing
tunes.

Do not repurpose a bitfield or reserved byte without verifying the complete
page layout, INI offsets, defaults, and migration behavior. A dedicated
setting needs a coordinated addition to the configuration struct, TunerStudio
INI, page-size/serialization handling, defaults, and tests. The multiplier
and enable control still need a reviewed, backward-compatible configuration
design. In particular, decide whether two-stroke mode itself enables the
feature or whether a separate opt-in flag is required; silently replacing the
physical MAP signal on every existing two-stroke tune would be unsafe.

## Current STM32 integration assessment

A source review of the official STM32 board implementation confirms that a
portable free-running timer cannot be assumed:

- TIM1 is assigned to fan, boost, VVT, and idle scheduling.
- TIM2 is assigned to ignition scheduling.
- TIM3 is assigned to injection scheduling.
- TIM4 is assigned to additional ignition scheduling on the F4 layout and
  the 1 ms interval on the F1 layout.
- TIM5 is assigned to additional injection channels on supported F4 boards.
- TIM11 (or TIM7 on some variants) is assigned to the 1 ms interval.
- The Bluepill F103 configuration exposes only the four timers listed for F1.

Consequently, reserving one of these timers globally would collide with
existing engine-control functions on supported configurations. A board- and
MCU-specific timer capability/ownership design is required before adding a
one-shot crank-angle scheduler. The F103 Bluepill cannot be treated as having
an extra timer.

The current ADC abstraction also does not provide a portable, guaranteed
non-blocking MAP conversion primitive for an arbitrary crank-angle callback.
The AVR `ANALOG_ISR` path is a free-running channel scan; it is not a
crank-triggered conversion interface. The ordinary MAP read path may call
`analogRead()`, which must not be moved into a high-priority timer ISR without
verifying the STM32 core's ADC behavior, conversion latency, interrupt safety,
and interaction with other analog channels.

The existing MAP path runs from the polled sensor loop. Once a completed
pseudo-MAP ADC value is available, it can be calibrated through the existing
`mapADCToMAP()` / `setMAPValuesFromReadings()` path, but integration must
avoid having the ordinary polling read overwrite that value or feeding the
pseudo-MAP value through unrelated cycle/ignition sampling algorithms.

### Integration gate

Do not enable pseudo-MAP on all STM32 boards merely because they use the
STM32duino core. Before implementing the hardware adapter, select and verify
a specific supported board/MCU and document its timer allocation, trigger
interrupt latency, ADC conversion mechanism, and safe handoff from ISR to the
main loop. Keep the feature disabled on unsupported targets. No generic
hardware adapter is claimed by the current hardware-independent core.

## Validation still required

- Unit tests for the hardware-independent state machine.
- Build coverage for supported STM32 targets and the normal AVR targets.
- Verification of timer ownership and ADC conversion timing on each enabled
  board.
- Bench/simulator validation of the sampled angle and signal polarity.
- Real-engine validation by a suitably equipped tester.

No hardware validation is claimed by this branch.


### MAP pin mapping is board-ID dependent

A follow-up review of `speeduino/src/pins/pinMapping.cpp` found that
`pinNumbers.pinMAP` is selected by the configured Speeduino board ID, not by
the STM32 MCU macro alone. The F407 default mapping assigns MAP to PC0
(ADC123-capable input), while the F407 Levin mapping assigns MAP to PA3
(also ADC123-capable). Other F407 board mappings may use a different pin.
Therefore a driver must not hard-code one ADC channel for every
`black_F407VE` firmware build. It must either constrain support to an explicit
board mapping or translate the selected `pinNumbers.pinMAP` to a verified
ADC channel at runtime/build time.

The same pin-mapping source assigns other analog sensors alongside MAP. For
example, the default F407 mapping uses PC1/PC2/PC3/PC4/PC5 for TPS/IAT/CLT/O2/
battery, while the Levin mapping uses PA2/PA0/PA1/PB0/PC2 and PC5 for its
analog sensors. These assignments reinforce that ADC/DMA ownership must be
reviewed against the active board mapping and all analog inputs, not just the
MAP pin. The mapping is selected from the tune's board ID, so MCU identity
alone is insufficient to select the ADC configuration.

No ADC channel or DMA stream is reserved by this change. The exact STM32duino
variant pin-to-channel table and the core's ADC implementation still need to
be checked before an adapter can safely take ownership of ADC1 or DMA.


### F407 MAP channel and STM32duino polling-path findings

The repository's F407 pin maps identify concrete ADC-capable MAP candidates,
but not one universal channel: the default F407 mapping uses PC0 (ADC123
input), whereas the Levin mapping uses PA3 (ADC123 input). Both map to ADC1
channels on STM32F407, but they are different channels (PC0/ADC channel 10;
PA3/ADC channel 3). This confirms that the active board ID must be known before
selecting the ADC channel. It does not establish that ADC1/DMA is otherwise
available to the pseudo-MAP driver.

The STM32duino core source snapshot reviewed during this investigation shows
that `analogRead()` calls `adc_read_value()`; the F4 HAL implementation creates
an ADC handle, configures the selected channel, starts conversion, waits with
`HAL_ADC_PollForConversion()`, reads the result, then stops/deinitializes the
ADC. This is a synchronous polling implementation, not a completion callback
that can safely be invoked from the crank timer ISR. The repository pins the
PlatformIO STM32 platform by a compatible-version range (`^19.5.0`), so the
exact resolved core revision must still be matched before relying on any
core-internal details or writing code against its HAL wrapper. The finding is
sufficient to reject moving ordinary `analogRead()` into the timing ISR; it is
not sufficient to claim a verified alternative ADC driver.

The remaining adapter blockers are now specific: resolve the exact core
revision used by the target build; constrain the supported board ID (or
implement and validate a pin-to-channel lookup); then establish ADC1/DMA and
interrupt ownership before adding an asynchronous conversion path.


### Exact PlatformIO STM32 framework dependency

The `platformio.ini` constraint `platformio/ststm32@^19.5.0` resolves its
framework package through the ST STM32 platform manifest. The manifest at the
19.5.0 tag specifies `framework-arduinoststm32` version
`~4.21200.0`, which is the PlatformIO package for STM32duino Arduino Core
2.12.0. This is more precise than the previously reviewed current-main source
snapshot; implementation decisions for this target should be checked against
the 2.12.0 source tree.

In the 2.12.0 source tree, the F4 `adc_read_value()` implementation is in
`libraries/SrcWrapper/src/stm32/analog.cpp`. It selects ADC1 for ordinary
external pins on this family, constructs a local ADC handle, initializes and
configures it, calls `HAL_ADC_Start()`, blocks in
`HAL_ADC_PollForConversion()`, reads the value, stops the ADC, and deinitializes
it. Therefore an asynchronous MAP implementation that shares ADC1 with
ordinary `analogRead()` calls would have conflicting peripheral lifecycle and
configuration ownership. It must not be added as an independent ADC1 handle
without coordinating all analog reads.

A dedicated ADC2 path was initially considered because F407 MAP-capable
pins PC0 and PA3 support ADC1/ADC2/ADC3 while the normal Arduino core path
selects ADC1. Inspection of the exact STM32duino 2.12.0 teardown code later
showed that `HAL_ADC_MspDeInit()` applies a generic ADC peripheral reset, so
ADC2 cannot be treated as isolated from ordinary ADC1 `analogRead()` calls.
Do not adopt ADC2 as an independent conversion engine under the stock core;
see the later "Exact STM32duino 2.12.0 ADC teardown" finding.

The platform constraint uses a compatible range rather than an exact platform
version. The manifest mapping above identifies the framework package expected
for platform 19.5.0; a reproducible build should record the actually resolved
PlatformIO platform and framework package versions (for example, via
`pio pkg list`) before relying on the dependency mapping.


### F407 ADC2 DMA routing and interrupt alternative

ST reference manual RM0090, DMA2 request mapping table (Table 44), maps ADC2 requests to DMA2 Stream 2 / Channel 1 or DMA2 Stream 3 / Channel 1 on the STM32F407. The two stream choices are alternatives for the same ADC2 request; only one is selected for a given driver. Stream 2 is the lower-numbered option, but that alone is not enough to reserve it: the full board firmware and any optional libraries must be checked for DMA2 Stream 2 ownership. The repository currently has no direct DMA2_Stream, HAL_DMA, or DMA_HandleTypeDef references in its STM32 board layer; the CAN driver has its own CAN IRQ handlers but no DMA usage. This is a source scan, not proof that every external library or future build option leaves the stream free.

DMA is not necessarily required for the two isolated MAP conversions. The STM32F4 HAL 2.12.0 ADC driver supports HAL_ADC_Start_IT() and HAL_ADC_IRQHandler(), with conversion completion delivered through HAL_ADC_ConvCpltCallback(). An ADC2 end-of-conversion interrupt could capture one result into a small mailbox and avoid DMA stream allocation. However, the F407 uses a shared ADC interrupt vector for ADC1/2/3, so the project must own and correctly dispatch that vector without replacing an existing handler or breaking another ADC client. The callback must remain bounded and must not call the normal synchronous analogRead() path.

Current implementation decision: prefer investigating one-shot ADC2 interrupt acquisition before adding DMA. It is the smaller resource footprint for two samThe initial preference for one-shot ADC2 interrupt acquisition is
superseded by the later exact-core review: the stock STM32duino ADC MSP
deinitialization resets the shared ADC peripheral domain. An independent ADC2
handle is therefore not a safe next step unless the core ADC ownership and
teardown behavior are deliberately changed. Shared ADC IRQ ownership and
board-specific pin mapping would still need verification in any redesigned
persistent ADC service._ADC_Start_IT, HAL_ADC_IRQHandler, HAL_ADC_ConvCpltCallback).

### TIM6 ownership caveat from STM32 HAL time-base templates

A further check of the STM32F4 HAL time-base implementation shows that TIM6 is
also used by ST's optional HAL time-base template: `HAL_InitTick()` can
configure TIM6 for a 1 ms tick, enable `TIM6_DAC_IRQn`, and dispatch through
`TIM6_DAC_IRQHandler()`. The STM32duino HardwareTimer documentation also
notes that TIM6/TIM7 may be consumed by core libraries such as Tone/Servo when
those features are enabled.

This does **not** prove that the Speeduino F407/F429 builds currently use TIM6
for HAL tick or Tone/Servo. It does mean that absence of a `Timer6` object in
Speeduino's board source is not sufficient evidence that TIM6 is free. Before
using TIM6, inspect the exact resolved STM32duino 2.12.0 build configuration,
linked HAL time-base implementation, startup/vector ownership, and enabled
core libraries for each target. If TIM6 is the HAL time base or its shared
`TIM6_DAC_IRQn` vector is owned elsewhere, it must not be reused by the
pseudo-MAP adapter.

References:
- ST STM32F4 HAL time-base template API and `TIM6_DAC_IRQHandler()`:
  https://mikrocontroller.ti.bfh.ch/halDoc/group__HAL__TimeBase__TIM.html
- STM32duino HardwareTimer documentation (TIM6/TIM7 may be used by Tone/Servo):
  https://stm32duino.github.io/dev/HardwareTimer-library/
- ST HAL ADC interrupt model (`HAL_ADC_Start_IT()`, IRQ handler, and
  conversion-complete callback):
  https://github.com/stm32duino/Arduino_Core_STM32/blob/main/system/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_adc.c

The timer and ADC ownership questions remain an integration gate; no TIM6 or
ADC2 resource is reserved by the current branch.

### Exact STM32duino 2.12.0 ADC teardown: separate ADC2 is not isolated

The pinned framework release can now be inspected directly at the upstream
`2.12.0` tag (commit `8c31e50`). In
`libraries/SrcWrapper/src/stm32/analog.cpp`, `adc_read_value()` creates a
local `ADC_HandleTypeDef`, resolves the selected pin's ADC instance through
`pinmap_peripheral(pin, PinMap_ADC)`, initializes it, starts a conversion,
waits in `HAL_ADC_PollForConversion()`, reads the result, stops the ADC, and
calls `HAL_ADC_DeInit()`. The ordinary F407 MAP path therefore remains a
blocking, short-lived HAL ADC session; it is not an asynchronous ADC service.

More importantly, the same file's `HAL_ADC_MspDeInit()` unconditionally calls
the generic `__HAL_RCC_ADC_FORCE_RESET()` / release-reset sequence before its
per-instance cleanup. On STM32F4 this generic ADC reset affects the shared ADC
peripheral domain, so a separate long-lived ADC2 handle cannot be assumed to
survive ordinary `analogRead()` calls using ADC1. The per-instance ADC2 clock
does not make the complete teardown independent. This closes the earlier
"dedicated ADC2" idea as a safe drop-in workaround under the stock core.

A future asynchronous driver must therefore coordinate ownership of the ADC
domain, not merely choose ADC2 or another ADC instance. Viable designs need a
deliberate core-level change that prevents ordinary analog reads from resetting
the active conversion engine, or a unified persistent ADC service that
multiplexes all analog channels and delivers MAP samples at the requested
crank phase. Do not add an independent ADC2 HAL handle on top of the stock
`analogRead()` implementation.

The exact release is confirmed by the PlatformIO 19.5.0 manifest, which
requires `framework-arduinoststm32 ~4.21200.0`, and the upstream
STM32duino 2.12.0 release notes. The HAL ADC driver documents the required
MSP/IRQ ownership for interrupt-driven conversions.

References:
- STM32duino Arduino Core 2.12.0 `analog.cpp`:
  https://github.com/stm32duino/Arduino_Core_STM32/blob/2.12.0/libraries/SrcWrapper/src/stm32/analog.cpp
- STM32duino Arduino Core 2.12.0 release:
  https://github.com/stm32duino/Arduino_Core_STM32/releases/tag/2.12.0
- STM32F4 HAL ADC driver in the same release:
  https://github.com/stm32duino/Arduino_Core_STM32/blob/2.12.0/system/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_adc.c

Implementation consequence: stop treating ADC2 interrupt acquisition as the
next adapter step. First design and validate a single ADC ownership model
compatible with every analog input and the normal Speeduino MAP/EMAP polling
path. Until then, keep pseudo-MAP hardware acquisition disabled.


### Existing STM32F4 ADC-DMA cache experiment in Speeduino

Issue [#1518](https://github.com/speeduino/speeduino/issues/1518) (opened
2026-07-09) documents an existing STM32 optimization experiment by
`gdiciocco` on the `stm32-optimized` branch. It includes a reusable
architectural precedent for this blocker: a board-side ADC cache that
registers configured analog pins, configures ADC1 in scan/continuous mode,
and transfers the regular-conversion sequence into a circular DMA buffer.
The experiment's `sensors.cpp` reads the cache first and falls back to
`analogRead()` when a pin is not registered. It also refreshes the registered
pin set when runtime analog-input configuration changes.

The inspected prototype files are:
- `speeduino/src/STM32_ADC/stm32_adc_cache.h`
- `speeduino/src/STM32_ADC/stm32_adc_cache.cpp`
- `speeduino/sensors.cpp` (cache registration and read integration)

This is more relevant than a second ADC handle: it moves all registered
external analog inputs onto one persistent ADC1/DMA acquisition owner, so the
normal sensor readers consume cached values rather than repeatedly invoking
the short-lived core `analogRead()` path. The prototype is explicitly
experimental and its issue states that it has not been validated on a running
engine. It must be reviewed and tested before reuse; this note does not import
or endorse it as production-ready.

For pseudo-MAP, the cache offers a possible route to a non-blocking phase
sample: the crank-angle event can snapshot the most recent MAP conversion
from the DMA buffer, rather than starting a blocking conversion inside the
timer ISR. However, this is only an approximation to a conversion initiated
at the exact crank angle. The prototype stores no per-channel conversion
timestamp, so the age of the MAP value at the event is not directly known.
The maximum age depends on the number and order of registered channels, ADC
clock, per-channel sample time, DMA update behavior, and any pauses/restarts
during configuration refresh. Those values must be measured or bounded before
the sampled crank phase can be claimed.

Specific review items before adapting this prototype:

1. Confirm every Speeduino analog consumer on the selected build uses the
   cache while it is active; any direct `analogRead()` call can invoke the
   core's ADC teardown and disrupt the DMA-owned ADC.
2. Confirm ADC1, DMA2 Stream 0 / Channel 0, its IRQ/vector requirements, and
   the selected board's pin/channel mapping are free for each supported
   configuration. The prototype's stream choice is not a global reservation.
3. Review failure paths: DMA/ADC init failure, partial channel registration,
   runtime reconfiguration while running, cache fallback, and restart after
   stop/deinit. A failed cache start must not leave sensor reads silently stale.
4. Add per-channel freshness/sequence metadata (or a provable scan-time bound)
   so the crank event can reject a stale MAP value and quantify worst-case
   phase error.
5. Ensure the MAP channel is sampled often enough for the target RPM and
   sensor source impedance. The prototype uses a fixed 15-cycle sample time;
   that must be validated for the actual MAP sensor and board analog front end.
6. Keep the DMA ISR and crank-event path bounded. Only copy a coherent sample
   and set a small handoff flag; do not perform calibration, filtering, or
   MAP history updates in either interrupt.
7. Preserve the normal analog sensor set, including dynamically configured
   auxiliary inputs, EMAP, barometric input, and any external pressure/knock
   inputs, when constructing or refreshing the ADC scan.

A useful first validation target is a signal-generator/bench test that compares
the DMA-buffer MAP sample against a separately timestamped reference at each
pseudo-MAP event over the supported RPM range. The error budget must include
both timer-event jitter and ADC sample age; the two must not be conflated.

This existing work changes the next engineering step: instead of inventing a
new ADC service from scratch, review the #1518 ADC cache prototype and extract
a narrow, testable board-level ADC-cache contract. The pseudo-MAP driver can
then consume a timestamped MAP sample from that contract. No code from the
prototype has been copied into this bounty branch, and no ADC/DMA hardware path
is enabled here.


### Detailed review of the #1518 ADC-DMA prototype (source inspection)

The prototype source at commit `bbcd3c8df6f80b788d18c6b1bd027e2c17942249`
was inspected directly. Its ADC cache is a useful single-owner starting point,
but it is not yet sufficient for crank-phase sampling:

- It configures ADC1 for continuous scan and circular DMA, with a fixed
  DMA2 Stream 0 / Channel 0 assignment and a maximum of 16 registered channels.
  The stream/channel choice is hard-coded in the prototype and must be checked
  against the exact F407/F429 build and any enabled libraries before reuse.
- The DMA buffer contains only raw 16-bit channel values. There is no per-channel
  conversion timestamp, scan counter, or freshness API, and no DMA half-transfer
  or transfer-complete callback publishes a coherent scan generation.
- `stm32AdcCacheRead()` directly reads the selected DMA buffer element. It
  does not return a timestamp or sequence and does not provide a snapshot
  boundary with the DMA writer. A crank event cannot determine whether the
  returned value was acquired before or after the requested phase, nor bound
  its age from the API alone.
- `readAnalogPin()` falls back to ordinary `analogRead()` if cache lookup
  fails. Under the stock STM32duino ADC lifecycle, that fallback may
  deinitialize/reset the shared ADC domain and disrupt the persistent ADC1
  owner. The production design must fail explicitly or transition the whole
  ADC service safely; it must not silently call the blocking core path while
  DMA ownership is active.
- Dynamic registration stops the active DMA/ADC, performs an initial
  `analogRead()`, appends the channel, then restarts the scan. This is a
  deliberate but potentially disruptive reconfiguration window. It needs a
  defined policy while the engine is running, including invalidating all
  cached timestamps and refusing pseudo-MAP events until a complete new scan
  has been observed.
- The prototype's fixed 15-cycle ADC sample time and scan ordering need
  validation against the actual sensor impedance, analog front end, channel
  count, and engine speed. Merely registering MAP does not make its conversion
  phase deterministic.

**Decision:** do not copy the prototype into the bounty branch as-is and do
not connect its raw cache value to `addFreshSample()`. First extract a unified
ADC owner that (a) owns every external analog conversion while active,
(b) has no uncoordinated `analogRead()` fallback, (c) publishes coherent
per-channel sample values with monotonically increasing sequence IDs and
acquisition timestamps, and (d) marks the service unavailable during
reconfiguration or failure. Only then can the existing pseudo-MAP freshness
contract be connected to the MAP channel. This is a source-level review; no
hardware behavior or timing performance is claimed.


### STM32 timer ownership review (Speeduino board adapter)

The current STM32 board adapter declares and initializes these timer objects:

- TIM1: idle control on channel 4; fan, boost, and VVT on channels 1–3.
- TIM2: ignition scheduling channels.
- TIM3: injection scheduling channels.
- TIM4: the 1 ms service on F103; otherwise used for additional ignition channels.
- TIM5: additional injection channels when configured.
- TIM11 (or TIM7 fallback): the 1 ms service on non-F103 STM32 targets.

The board adapter does not currently declare a TIM6 HardwareTimer object. This makes TIM6 a candidate for investigation on a specifically supported F4 MCU, not proof that it is free or safe. The audit must still account for the exact MCU's timer IRQ mapping, HAL/core ownership, DAC trigger use, any linked library, and startup/deinit lifecycle.

The STM32duino HardwareTimer implementation was inspected at the source revision used for the core review. HardwareTimer::setup() registers the object in the core's global HardwareTimer_Handle[] table, enables the timer clock, configures the update and capture/compare NVIC IRQs, and initializes the HAL timer handle. resume() enables the update interrupt when an update callback is registered. Therefore, an adapter must use the core's ownership model consistently; directly enabling a competing TIM6 IRQ or independently manipulating the same timer registers would risk conflicting with the core. The wrapper's Arduino channel API covers channels 1–4; an update-only basic-timer design would need to be explicitly checked against the exact target's timer index and IRQ definitions.

The current platformio.ini uses platformio/ststm32@^19.5.0 for the STM32 environments but does not pin an exact framework package revision in the project file. A reproducible timer-adapter build therefore needs the resolved PlatformIO package/framework versions recorded from an actual build, not inferred from the version constraint.

**Decision:** no TIM6 adapter is added yet. The next implementation gate is a target-specific audit for the selected MCU (initially the Black F407VE environment): verify TIM6 exists in the selected device headers, its update IRQ and vector are not claimed by another component, DAC is not configured to depend on its trigger, the core's TIMER_NUM/index mapping includes it, and an update-only HardwareTimer instance can be initialized and stopped without changing existing timer behavior. F429 support must be audited separately; no shared F4-family assumption is sufficient.


### Follow-up: TIM6 is not wired through the generic HardwareTimer IRQ dispatcher

A deeper inspection of the same STM32duino core revision changes the TIM6 assessment. The core's timer index helper recognizes TIM6 when TIM6_BASE is defined, and the timer clock helper can enable/disable its clock. However, the inspected HardwareTimer.cpp IRQ-dispatch section does not define a TIM6_DAC_IRQHandler (nor a TIM6_IRQHandler) that forwards the shared vector to HardwareTimer_Handle[TIMER6_INDEX]. The timer.h compatibility header maps the F4 TIM6 interrupt name to TIM6_DAC_IRQHandler when DAC_BASE/DAC1_BASE is present, but that name mapping alone does not provide a dispatcher. The F4 HAL timebase template contains a TIM6_DAC_IRQHandler for its own timebase handle; that template is not proof that the normal Arduino core build links this handler for a user HardwareTimer instance.

Consequently, constructing HardwareTimer(TIM6) is not sufficient evidence that an update callback will execute on STM32F4. A custom vector handler would have to own the shared TIM6_DAC interrupt and correctly service both timer and DAC pending sources if DAC is enabled. Replacing or duplicating a core/HAL handler without checking the final link and all enabled features would be unsafe. **TIM6 is therefore not approved as the pseudo-MAP timer via the generic HardwareTimer API.** Re-open this only after a target build proves the actual linked vector and a design explicitly handles the shared DAC IRQ; otherwise select another timer/approach.


### Alternative timer candidate: TIM9 on STM32F407/F429

The STM32duino core does provide a TIM9 IRQ dispatcher. On STM32F4, `timer.h` aliases `TIM9_IRQHandler` / `TIM9_IRQn` to the shared `TIM1_BRK_TIM9_IRQHandler` / `TIM1_BRK_TIM9_IRQn` vector, and `HardwareTimer.cpp` dispatches that vector to `HardwareTimer_Handle[TIMER9_INDEX]`. This differs from TIM6, for which the corresponding dispatcher was absent in the inspected core revision. TIM9 is therefore a materially better candidate for a one-shot pseudo-MAP delay timer on the F407VE and F429VIT targets.

The Speeduino STM32 board adapter currently constructs TIM1, TIM2, TIM3, TIM4, TIM5, and TIM11/TIM7, but not TIM9. TIM1 is used for idle/auxiliary compare channels; its break interrupt is not configured in the inspected adapter. TIM9's shared vector must nevertheless be treated as shared ownership: enabling TIM1 break handling in a future feature would require a combined handler strategy, and the final link must confirm the core's alias resolves to the shared vector exactly once.

TIM9 is a 16-bit general-purpose timer on the selected F4 parts, so the existing software countdown chunking to a maximum interval of 65535 timer ticks can be reused. This is only a timer candidate review; no `HardwareTimer Timer9` object, callback, or firmware integration has been added. Before doing so, the F407 and F429 variants must each confirm `TIM9_BASE`, the shared IRQ macro, the timer clock source/frequency, and no conflicting user in enabled libraries. F401/F411 support is explicitly not implied by this review.

**Preferred next experiment:** add a compile-time guarded TIM9 update-only timer adapter for the Black F407VE environment, configure a bounded one-shot interval using the core `HardwareTimer` API, and verify the linked vector/build before enabling pseudo-MAP. Do not enable it on other targets until separately audited.


### TIM9 HardwareTimer API and initialization constraints

The STM32duino `HardwareTimer` header exposes the update-only API required for a future one-shot adapter: `attachInterrupt(callback_function_t)`, `detachInterrupt()`, `setOverflow(value, format)`, `setPrescaleFactor()`, `setCount()`, `refresh()`, `pause()`, and `resume()`. `TIMER_OUTPUT_DISABLED` is documented as the no-output mode, but update callbacks are attached independently of output channels. The current Speeduino adapter initializes the existing periodic TIM11 service before the auxiliary/scheduling timer configuration; a TIM9 instance should be initialized in the general timer setup section and must remain paused until a valid crank-derived event is armed.

For TIM9's 16-bit counter, a microsecond prescaler must be computed from `getTimerClkFreq()` and checked for exact divisibility and valid range. The `HardwareTimer` API's `MICROSEC_FORMAT` conversion should be preferred over hand-written APB clock assumptions, but its resulting ARR/PSC values must be confirmed from the selected F407 build. Reprogramming a one-shot from inside its update callback needs care: clear/stop the old event, set the next bounded chunk, reset CNT, force register refresh while stopped, then resume; the callback must not accidentally leave an immediate pending update flag that causes a second callback. This behavior is not yet validated by a target build.

The TIM9 vector is shared with TIM1 break. Existing Speeduino code uses TIM1 compare channels for auxiliaries and idle, not the break input, but this is not a guarantee that the break source is unused by every board configuration or library. The final linked ELF/map and vector ownership must be checked. No code should define a competing `TIM1_BRK_TIM9_IRQHandler`; the core's dispatcher must remain the sole vector owner.

**Implementation gate remains:** add a guarded TIM9 adapter only after the Black F407VE build verifies `TIM9_BASE`, `TIM9_INDEX`, the shared IRQ alias, actual timer clock and counter width, and a callback smoke test. The adapter callback should only advance the bounded countdown and signal the acquisition layer; it must not call `analogRead()` or perform a blocking ADC conversion in interrupt context.
