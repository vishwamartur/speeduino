# Speeduino issue #166 — implementation status

**Repository:** [vishwamartur/speeduino](https://github.com/vishwamartur/speeduino)  
**Branch:** `feature/two-stroke-pseudo-map-core`  
**Upstream issue:** [speeduino/speeduino#166 — 2S pseudo MAP value ($100)](https://github.com/speeduino/speeduino/issues/166)  
**Status:** Core logic, timestamped ADC freshness contract, and partial MAP-pipeline plumbing implemented; hardware acquisition, configuration, and validation are still outstanding.

## What is implemented

### 1. Hardware-independent pseudo-MAP engine

File: `speeduino/src/controllers/sensors/pseudo_map.h`

- Defines the requested sampling phases: TDC (0° ATDC) and 140° ATDC.
- Normalizes crank angles, including negative and 360°/720°-style values and trigger-angle offsets.
- Converts angular distance to microsecond delays using measured 360° revolution time.
- Handles exact-angle/immediate events and rejects unknown revolution timing.
- Provides a scheduler that prevents duplicate outstanding sample events.
- Validates TDC/140° sample order and rejects invalid or incomplete pairs.
- Calculates `(maximumAdc - minimumAdc) * multiplier`, validates ADC bounds, and saturates to the 10-bit ADC range (0–1023).
- Includes acquisition reset, timer countdown/chunking for narrow counters, and 32-bit generation tokens to reject stale timer/ADC callbacks after reset or rescheduling.
- Adds `adc_sample_cache_t`, a hardware-independent timestamped ADC snapshot contract with 10-bit range validation, 32-bit sequence numbers, explicit invalidation, wrap-safe age checks, and a configurable maximum sample age. The adapter must still protect multi-field publication/read with its platform critical section.
- Adds `timed_acquisition_t::addFreshSample()`: a crank-event sample is accepted only if the cached ADC conversion timestamp is within the configured age limit. Missing/stale samples cancel the event and discard any partial TDC/140-degree pair.

### 2. Unit-test source and registration

Files:
- `test/test_decodergeneric/test_pseudo_map.cpp`
- `test/test_decodergeneric/main.cpp`

The test source covers angle/delay calculations, wraparound, trigger offsets, immediate events, pair ordering, multiplier/saturation, reset behavior, timer chunking, timed acquisition, early samples, and stale callback generations. The test suite is registered with the generic decoder test runner.
- Adds tests for freshness boundary behavior, 32-bit sequence tracking, stale-sample rejection, preventing the same cached conversion from being reused at both crank phases, and preventing reuse after acquisition reset.

**Important:** These tests have been added but have not been executed in a verified build environment. Their presence is not evidence that they pass.

### 3. MAP pipeline publication plumbing

Files:
- `speeduino/sensors.cpp`
- `speeduino/sensors.h`
- `speeduino/speeduino.ino`

- Adds a bounded 10-bit pseudo-MAP ADC publication interface.
- Adds an enable/disable handoff for the synthetic ADC value.
- The MAP read path can consume a published pseudo ADC value and pass it through the existing MAP calibration/conversion path.
- The pseudo path avoids the ordinary MAP sampling algorithm overwriting the paired synthetic value.
- Engine-stop handling disables pseudo-MAP publication.

**Boundary:** This is a publication seam, not a working crank-angle-to-ADC hardware driver. No current adapter supplies real TDC/140° samples to it.

### 4. Engineering investigation and integration notes

File: `docs/two-stroke-pseudo-map.md`

Documents:
- Existing timer assignments and why a timer cannot be assumed free across all Speeduino boards.
- Board-ID-dependent MAP pin mapping on F407 variants.
- STM32duino 2.12.0 blocking `analogRead()` behavior and shared ADC teardown/reset issue.
- Why an independent ADC2 driver is unsafe under the stock ADC lifecycle.
- The existing experimental ADC-DMA cache work associated with issue #1518 and the freshness/ownership gaps that must be reviewed before adapting it. A direct source review of the prototype identified its fixed DMA2 Stream 0/Channel 0 assignment, raw-value-only circular buffer, lack of scan timestamps/generation callbacks, uncoordinated `analogRead()` fallback, and ADC stop/restart during dynamic pin registration.
- Risks around timer ownership, DMA stream/vector ownership, sample age, MAP/EMAP coexistence, and configuration compatibility.

## What is not implemented yet

### Critical — required before the feature can acquire valid samples

1. **Crank-angle hardware adapter:** connect the decoder's crank-angle/revolution-time information to a real one-shot scheduling mechanism and the pseudo-MAP scheduler.
2. **Verified timer ownership:** choose a timer/interrupt for a specific supported MCU/board only after proving it does not conflict with ignition, injection, 1 ms scheduling, HAL tick, DAC, or optional core libraries. TIM6 is only a candidate, not confirmed free.
3. **Unified ADC ownership:** implement or adapt one persistent ADC service for the configured analog inputs. Do not add a separate ADC2 handle on top of stock STM32duino `analogRead()`; its deinitialization resets the shared ADC domain.
4. **Connect timestamped/fresh MAP samples:** the new cache contract is only a software primitive. The board ADC service must publish conversion timestamps and sequence numbers, enforce a measured maximum age at the crank event, and protect the multi-field snapshot with a platform critical section. A stale DMA-cache value cannot be treated as an exact crank-angle sample.
5. **ISR-to-main-loop handoff:** timer/ADC interrupt handlers should only capture bounded data and signal completion. Pair calculation, MAP calibration/history, and publication must run in a safe context.
6. **Lifecycle handling:** cancel timers and invalidate in-flight ADC results on sync loss, engine stop, decoder rebuild, invalid revolution timing, ADC failure, and runtime analog-channel reconfiguration.

### Configuration and behavior

7. Add a backward-compatible user setting for the multiplier and an enable/selection mechanism. Existing packed configuration fields are fully allocated; do not silently repurpose bits or alter EEPROM/INI layout without a migration and compatibility plan.
8. Confirm multiplier semantics with the issue requester. Current core arithmetic applies it to the raw ADC delta and clamps to 0–1023; this interpretation is not yet confirmed.
9. Define exactly when pseudo-MAP is enabled and what fallback is used. Do not silently replace normal MAP behavior on every existing two-stroke tune.
10. Verify MAP history, filtering, MAP acceleration enrichment, EMAP acquisition, and all other analog inputs remain correct when the new ADC acquisition path is active.

### Validation and delivery

11. Run the new native/unit tests and fix any failures.
12. Build the relevant AVR targets and each explicitly supported STM32 target with the actual resolved PlatformIO/framework versions.
13. Add automated tests for ADC-cache ownership/failure/freshness and timer adapter behavior where feasible.
14. Bench-test with a signal generator or equivalent timestamped pressure/ADC source across the supported RPM range; quantify timer jitter and ADC sample-age error separately.
15. Validate on real two-stroke hardware with an appropriate tester. No hardware validation is currently claimed.
16. Rebase/refresh against upstream if required, complete code review, then open the upstream PR and coordinate the bounty submission. No upstream PR has been opened.

## Current verification snapshot

- Fork branch comparison before this status refresh: **70 commits ahead, 0 behind** `master`.
- Latest implementation commits include `ff4631c81590105164531092c16a83ef6fa47adf` (test cached-conversion reuse rejection after reset) and `10a3369b1d947d154747a99b38693513f96f1fcf` (document ADC-DMA prototype review).
- Unit tests: added and registered; execution not verified.
- Firmware build: not verified.
- CI: no successful run has been established for the latest branch commit.
- Hardware validation: not performed.
- Upstream PR: not opened.
- Bounty completion/payment: not claimed.

## Recommended implementation order

1. Select one explicit STM32F4 board variant for the first hardware implementation.
2. Audit and adapt the existing ADC-DMA cache prototype, first proving all analog reads use the unified owner and adding sample freshness/sequence information.
3. Prove a timer and IRQ resource are available in the exact target build.
4. Implement the board adapter and connect it to the already-tested-in-source hardware-independent acquisition state machine.
5. Run native tests and target builds; fix failures before opening the upstream PR.
6. Bench-validate phase error and sensor behavior, then document hardware test results and request review.

This status file deliberately distinguishes implemented software scaffolding from the still-missing hardware path. The bounty request is not complete until the remaining acquisition, configuration, build/test, and validation work is finished.


### Latest timer-ownership investigation

- Audited the active STM32 board adapter initialization: TIM1 is assigned to idle/auxiliary outputs, TIM2 to ignition, TIM3 to injection, TIM4 to the F103 1 ms service or extra ignition, TIM5 to extra injection, and TIM11/TIM7 to the non-F103 1 ms service.
- TIM6 has no current HardwareTimer object in this adapter, but this is only a candidate finding; it does not establish that the MCU IRQ, DAC trigger, core timer index, or another library leaves TIM6 available.
- Inspected STM32duino HardwareTimer source: setup() registers the instance in the core global timer-object table and configures timer/NVIC ownership; resume() enables the update interrupt for an update callback. Any adapter must follow that ownership model and validate update-only operation on the exact MCU.
- platformio.ini constrains the STM32 platform to ^19.5.0 but does not pin the resolved framework package. Exact build provenance still needs to be captured from a real PlatformIO build.
- No TIM6 code was added because the exact F407/F429 IRQ/index/DAC checks are not yet proven. The hardware adapter remains blocked rather than risking a collision with ignition, injection, or the 1 ms scheduler.


### TIM6 IRQ-dispatcher finding

A deeper STM32duino source audit found that HardwareTimer's index and clock helpers recognize TIM6, but the inspected HardwareTimer.cpp does not provide a TIM6_DAC_IRQHandler/TIM6_IRQHandler dispatcher that forwards the shared vector to the registered timer handle. The F4 timer-name mapping is not itself an interrupt handler. The HAL timebase template has a TIM6_DAC_IRQHandler for its own timebase handle, but that does not establish that the ordinary Arduino build links it for a user HardwareTimer. A custom handler would own the shared TIM6/DAC vector and must preserve DAC servicing. Therefore TIM6 is not approved through the generic HardwareTimer API; a final target link/map audit or a different timing resource is required before any implementation.


### TIM9 alternative timer audit

- TIM9 has a real dispatcher in STM32duino `HardwareTimer.cpp`; on F4 its IRQ is aliased to the shared `TIM1_BRK_TIM9` vector and dispatches to `HardwareTimer_Handle[TIMER9_INDEX]`.
- Speeduino currently does not instantiate TIM9. TIM1 uses output-compare channels for idle/auxiliaries, but the inspected board adapter does not configure its break interrupt. Shared-vector ownership still needs a final link/build check.
- TIM9 is a 16-bit timer on F407/F429, compatible with software countdown chunking at 65535 ticks. This makes it the preferred timer candidate over TIM6.
- No adapter was added in this review; F407 is the proposed first compile-time target. F429 and F401/F411 require separate checks before support.


### TIM9 API-level implementation constraints

- The STM32duino header exposes update callback attach/detach, overflow, prescaler, counter, refresh, pause and resume methods needed for a one-shot adapter without output channels.
- Timer should remain paused until a crank-derived event is armed; initialize in the normal timer setup section, not as an independently competing IRQ.
- For a 16-bit timer, derive prescaler from `getTimerClkFreq()` and validate actual PSC/ARR values in the F407 build. Do not assume APB clock values.
- A callback that rearms the next countdown chunk must stop/reset/reprogram/refresh/restart safely and clear pending update state; this behavior is not yet build- or hardware-verified.
- TIM9 shares the TIM1-break vector. Keep STM32duino's dispatcher as sole vector owner and inspect final link/map. Adapter ISR must not call `analogRead()` or block on ADC conversion.
