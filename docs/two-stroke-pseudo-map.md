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
coverage for every supported target. The present branch does not yet contain
such an adapter.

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

## Validation still required

- Unit tests for the hardware-independent state machine.
- Build coverage for supported STM32 targets and the normal AVR targets.
- Verification of timer ownership and ADC conversion timing on each enabled
  board.
- Bench/simulator validation of the sampled angle and signal polarity.
- Real-engine validation by a suitably equipped tester.

No hardware validation is claimed by this branch.
