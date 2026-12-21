#pragma once

#include <stdint.h>

/**
 * @file pseudo_map.h
 * @brief Deterministic two-stroke pseudo-MAP sampling calculations.
 *
 * This header deliberately contains no hardware timer or ADC calls. It provides
 * the angle/delay and sample-pair logic used by a board-specific scheduler.
 */
namespace pseudo_map
{
static constexpr uint16_t MIN_SAMPLE_ANGLE = 0U;
static constexpr uint16_t MAX_SAMPLE_ANGLE = 140U;
static constexpr uint16_t ADC_MAX = 1023U;

/**
 * Select the next sample angle strictly ahead of the current crank angle and
 * calculate its delay using the measured time for one 360-degree revolution.
 * crankAngle may include a sequential 360-degree offset or be negative.
 * Returns false when the revolution time is unknown.
 */
static inline bool nextSample(uint16_t &targetAngle, uint32_t &delayUs,
                              int16_t crankAngle, uint32_t revolutionTimeUs,
                              int16_t triggerAngle = 0)
{
  if (revolutionTimeUs == 0U) { return false; }

  // Decoder crank angles include page4.triggerAngle (the angle ATDC of
  // trigger tooth #1). Convert to a TDC-relative angle before scheduling.
  int32_t normalized = ((int32_t)crankAngle - (int32_t)triggerAngle) % 360L;
  if (normalized < 0) { normalized += 360L; }

  uint16_t deltaAngle;
  if (normalized < MAX_SAMPLE_ANGLE)
  {
    targetAngle = MAX_SAMPLE_ANGLE;
    deltaAngle = MAX_SAMPLE_ANGLE - (uint16_t)normalized;
  }
  else
  {
    targetAngle = MIN_SAMPLE_ANGLE;
    deltaAngle = 360U - (uint16_t)normalized;
  }

  // Use 64-bit intermediate arithmetic to avoid overflow at low engine speeds.
  uint64_t delay = ((uint64_t)revolutionTimeUs * deltaAngle + 180U) / 360U;
  if (delay == 0U) { delay = 1U; }
  if (delay > UINT32_MAX) { return false; }
  delayUs = (uint32_t)delay;
  return true;
}

/**
 * Select the next sampling event, including an immediate event when the
 * decoder reports that the crank is exactly at a sample angle. Pass the
 * previously sampled angle (or UINT16_MAX when none has been sampled in the
 * current scheduling cycle) to prevent repeatedly scheduling the same event.
 *
 * The caller must record the returned target as sampled before requesting
 * another event at the same crank angle.
 */
static inline bool nextSampleEvent(uint16_t &targetAngle, uint32_t &delayUs,
                                   int16_t crankAngle, uint32_t revolutionTimeUs,
                                   int16_t triggerAngle, uint16_t lastSampleAngle)
{
  if (revolutionTimeUs == 0U) { return false; }

  int32_t normalized = ((int32_t)crankAngle - (int32_t)triggerAngle) % 360L;
  if (normalized < 0) { normalized += 360L; }

  if ((normalized == MIN_SAMPLE_ANGLE || normalized == MAX_SAMPLE_ANGLE)
      && lastSampleAngle != (uint16_t)normalized)
  {
    targetAngle = (uint16_t)normalized;
    delayUs = 0U;
    return true;
  }

  return nextSample(targetAngle, delayUs, crankAngle, revolutionTimeUs, triggerAngle);
}

/**
 * Stateful wrapper for the angle scheduler. The board-specific timer driver
 * owns one instance, calls next() to arm its one-shot timer, and calls
 * markSampled() after the ADC conversion completes. reset() must be called
 * whenever decoder synchronization is lost or the engine stops.
 */
struct scheduler_t
{
  uint16_t lastSampleAngle = UINT16_MAX;
  uint16_t pendingSampleAngle = UINT16_MAX;
  bool hasPendingSample = false;

  void reset()
  {
    lastSampleAngle = UINT16_MAX;
    pendingSampleAngle = UINT16_MAX;
    hasPendingSample = false;
  }

  bool next(uint16_t &targetAngle, uint32_t &delayUs,
            int16_t crankAngle, uint32_t revolutionTimeUs,
            int16_t triggerAngle)
  {
    // Do not arm a second event until the outstanding ADC sample is completed.
    if (hasPendingSample) { return false; }

    if (!nextSampleEvent(targetAngle, delayUs, crankAngle,
                         revolutionTimeUs, triggerAngle, lastSampleAngle))
    {
      return false;
    }

    pendingSampleAngle = targetAngle;
    hasPendingSample = true;
    return true;
  }

  bool markSampled(uint16_t sampleAngle)
  {
    // Only accept the sample that was actually scheduled.
    if (!hasPendingSample || sampleAngle != pendingSampleAngle)
    {
      reset();
      return false;
    }

    lastSampleAngle = sampleAngle;
    pendingSampleAngle = UINT16_MAX;
    hasPendingSample = false;
    return true;
  }
};

/**
 * Split a positive delay into a bounded timer interval and a remaining delay.
 * Board adapters for narrow hardware counters can repeatedly arm maxIntervalUs
 * until the final interval is reached. A zero interval is rejected to prevent
 * an adapter from accidentally programming an immediate/ambiguous timer event.
 */
static inline bool nextTimerInterval(uint32_t remainingDelayUs,
                                     uint32_t maxIntervalUs,
                                     uint32_t &intervalUs,
                                     uint32_t &remainingAfterUs)
{
  if (remainingDelayUs == 0U || maxIntervalUs == 0U) { return false; }

  if (remainingDelayUs > maxIntervalUs)
  {
    intervalUs = maxIntervalUs;
    remainingAfterUs = remainingDelayUs - maxIntervalUs;
  }
  else
  {
    intervalUs = remainingDelayUs;
    remainingAfterUs = 0U;
  }
  return true;
}

/**
 * Stateful countdown for hardware timers whose counter cannot represent the
 * full crank-angle delay. The adapter arms each returned interval and calls
 * advance() from its timer callback. cancel() invalidates any outstanding
 * callback after engine stop or decoder sync loss.
 */
struct timer_countdown_t
{
  uint32_t remainingUs = 0U;
  bool active = false;

  void cancel()
  {
    remainingUs = 0U;
    active = false;
  }

  bool start(uint32_t delayUs, uint32_t maxIntervalUs, uint32_t &intervalUs)
  {
    if (delayUs == 0U || maxIntervalUs == 0U)
    {
      cancel();
      return false;
    }

    uint32_t nextRemaining = 0U;
    if (!nextTimerInterval(delayUs, maxIntervalUs, intervalUs, nextRemaining))
    {
      cancel();
      return false;
    }

    remainingUs = nextRemaining;
    active = true;
    return true;
  }

  // Returns true when the final interval has elapsed and the sample event
  // should fire. Otherwise writes the next bounded interval for the adapter.
  bool advance(uint32_t maxIntervalUs, uint32_t &intervalUs)
  {
    if (!active || maxIntervalUs == 0U) { return false; }

    if (remainingUs == 0U)
    {
      active = false;
      return true;
    }

    uint32_t nextRemaining = 0U;
    if (!nextTimerInterval(remainingUs, maxIntervalUs, intervalUs, nextRemaining))
    {
      cancel();
      return false;
    }

    remainingUs = nextRemaining;
    return false;
  }
};

/**
 * Single-writer ADC sample snapshot for a board-level ADC/DMA adapter.
 *
 * publish() must be called only after a complete conversion value and its
 * acquisition timestamp are available. readFresh() rejects invalid ADC data
 * and samples older than maxAgeUs. Unsigned subtraction intentionally handles
 * micros()/32-bit timer wrap, provided maxAgeUs is less than 2^31 microseconds.
 *
 * This is a plain-data handoff: callers sharing it between an ISR/DMA callback
 * and main loop must protect the copy/update with the platform's critical
 * section or use an equivalent atomic snapshot. It does not make multi-field
 * access atomic by itself.
 */
struct adc_sample_cache_t
{
  uint16_t adc = 0U;
  uint32_t timestampUs = 0U;
  uint16_t sequence = 0U;
  bool valid = false;

  void invalidate()
  {
    valid = false;
  }

  bool publish(uint16_t sampleAdc, uint32_t sampleTimestampUs)
  {
    if (sampleAdc > ADC_MAX)
    {
      invalidate();
      return false;
    }

    adc = sampleAdc;
    timestampUs = sampleTimestampUs;
    ++sequence;
    valid = true;
    return true;
  }

  bool readFresh(uint32_t nowUs, uint32_t maxAgeUs,
                 uint16_t &sampleAdc, uint16_t &sampleSequence) const
  {
    // Signed-range restriction makes wrap-safe unsigned age comparisons
    // unambiguous for ordinary monotonic 32-bit microsecond clocks.
    if (!valid || maxAgeUs >= 0x80000000UL) { return false; }

    const uint32_t ageUs = nowUs - timestampUs;
    if (ageUs > maxAgeUs) { return false; }

    sampleAdc = adc;
    sampleSequence = sequence;
    return true;
  }
};

/** Apply the issue's multiplier to a raw 10-bit ADC delta, saturating at ADC_MAX. */
static inline uint16_t calculateAdc(uint16_t minimumAdc, uint16_t maximumAdc,
                                    uint16_t multiplier)
{
  if (minimumAdc > ADC_MAX || maximumAdc > ADC_MAX || maximumAdc < minimumAdc)
  {
    return 0U;
  }
  uint32_t value = (uint32_t)(maximumAdc - minimumAdc) * multiplier;
  return (value > ADC_MAX) ? ADC_MAX : (uint16_t)value;
}

/**
 * Collect one TDC/140-degree sample pair. A TDC sample starts a fresh pair;
 * a 140-degree sample completes it. An incomplete or out-of-range pair is
 * never published.
 */
struct sample_pair_t
{
  uint16_t minimumAdc = 0U;
  bool hasMinimum = false;

  void reset()
  {
    minimumAdc = 0U;
    hasMinimum = false;
  }

  bool add(uint16_t sampleAngle, uint16_t adc, uint16_t multiplier,
           uint16_t &pseudoMapAdc)
  {
    if (adc > ADC_MAX) { reset(); return false; }

    if (sampleAngle == MIN_SAMPLE_ANGLE)
    {
      minimumAdc = adc;
      hasMinimum = true;
      return false;
    }

    if (sampleAngle == MAX_SAMPLE_ANGLE && hasMinimum)
    {
      if (adc < minimumAdc)
      {
        hasMinimum = false;
        return false;
      }
      pseudoMapAdc = calculateAdc(minimumAdc, adc, multiplier);
      hasMinimum = false;
      return true;
    }

    // Any unexpected sample means the expected TDC-to-140-degree sequence
    // was interrupted. Do not combine readings from different revolutions.
    reset();
    return false;
  }
};

/**
 * Hardware-independent pseudo-MAP acquisition state. Keeps event scheduling
 * and the TDC/140-degree ADC pair in lockstep so decoder loss or a rejected
 * event cannot leave a stale minimum-pressure sample available.
 */
struct acquisition_t
{
  scheduler_t scheduler;
  sample_pair_t samples;

  void reset()
  {
    scheduler.reset();
    samples.reset();
  }

  bool next(uint16_t &targetAngle, uint32_t &delayUs,
            int16_t crankAngle, uint32_t revolutionTimeUs,
            int16_t triggerAngle)
  {
    // A zero revolution time means the decoder no longer has a usable speed
    // estimate. Discard both the pending event and any half-completed pair so
    // samples from before and after a sync/speed interruption cannot be mixed.
    if (revolutionTimeUs == 0U)
    {
      reset();
      return false;
    }

    return scheduler.next(targetAngle, delayUs, crankAngle,
                          revolutionTimeUs, triggerAngle);
  }

  bool addSample(uint16_t sampleAngle, uint16_t adc, uint16_t multiplier,
                 uint16_t &pseudoMapAdc)
  {
    if (!scheduler.markSampled(sampleAngle))
    {
      samples.reset();
      return false;
    }
    return samples.add(sampleAngle, adc, multiplier, pseudoMapAdc);
  }
};


/**
 * Hardware-independent orchestration for a board adapter. schedule() reserves
 * the next acquisition event and returns either intervalUs==0 for an immediate
 * sample or a bounded timer interval to arm. onTimer() is called for each
 * timer expiry; it returns true only when the crank-angle event is due.
 */
struct timed_acquisition_t
{
  acquisition_t acquisition;
  timer_countdown_t timer;
  uint32_t maxIntervalUs = 0U;
  bool eventReady = false;
  uint16_t eventGeneration = 0U;
  uint16_t lastAdcSequence = 0U;
  bool hasLastAdcSequence = false;

  void reset()
  {
    acquisition.reset();
    timer.cancel();
    maxIntervalUs = 0U;
    eventReady = false;
    lastAdcSequence = 0U;
    hasLastAdcSequence = false;
    ++eventGeneration; // Invalidate callbacks already queued by the hardware.
  }

  bool schedule(uint16_t &targetAngle, uint32_t &intervalUs,
                int16_t crankAngle, uint32_t revolutionTimeUs,
                int16_t triggerAngle, uint32_t timerMaxIntervalUs,
                uint16_t *callbackToken = nullptr)
  {
    uint32_t delayUs = 0U;
    eventReady = false;
    ++eventGeneration;
    if (callbackToken != nullptr) { *callbackToken = eventGeneration; }
    if (timerMaxIntervalUs == 0U
        || !acquisition.next(targetAngle, delayUs, crankAngle,
                             revolutionTimeUs, triggerAngle))
    {
      reset();
      return false;
    }

    maxIntervalUs = timerMaxIntervalUs;
    if (delayUs == 0U)
    {
      timer.cancel();
      intervalUs = 0U;
      eventReady = true;
      return true;
    }

    if (!timer.start(delayUs, maxIntervalUs, intervalUs))
    {
      reset();
      return false;
    }
    return true;
  }

  // Hardware adapters capture the token when arming a timer. A delayed IRQ
  // from an earlier arm must not expire a newer event.
  bool onTimer(uint16_t callbackToken, uint32_t &nextIntervalUs)
  {
    if (callbackToken != eventGeneration || eventReady) { return false; }
    eventReady = timer.advance(maxIntervalUs, nextIntervalUs);
    return eventReady;
  }

  bool onTimer(uint32_t &nextIntervalUs)
  {
    return onTimer(eventGeneration, nextIntervalUs);
  }

  bool addSample(uint16_t callbackToken, uint16_t sampleAngle, uint16_t adc,
                 uint16_t multiplier, uint16_t &pseudoMapAdc)
  {
    // Ignore callbacks from an event invalidated by reset or rescheduling.
    if (callbackToken != eventGeneration) { return false; }

    if (!eventReady || adc > ADC_MAX
        || !acquisition.scheduler.hasPendingSample
        || acquisition.scheduler.pendingSampleAngle != sampleAngle)
    {
      reset();
      return false;
    }

    eventReady = false;
    timer.cancel();
    return acquisition.addSample(sampleAngle, adc, multiplier, pseudoMapAdc);
  }

  bool addSample(uint16_t sampleAngle, uint16_t adc, uint16_t multiplier,
                 uint16_t &pseudoMapAdc)
  {
    return addSample(eventGeneration, sampleAngle, adc, multiplier, pseudoMapAdc);
  }

  /**
   * Consume the latest buffered ADC sample only when its acquisition timestamp
   * is within maxAgeUs of the crank event. The caller must obtain the cache
   * snapshot under the same critical section used by its ADC publisher.
   * A stale/missing sample invalidates this event and any partial pair.
   */
  bool addFreshSample(uint16_t callbackToken, uint16_t sampleAngle,
                      const adc_sample_cache_t &cache, uint32_t eventTimeUs,
                      uint32_t maxAgeUs, uint16_t multiplier,
                      uint16_t &pseudoMapAdc, uint16_t &sampleSequence)
  {
    if (callbackToken != eventGeneration) { return false; }

    uint16_t sampleAdc = 0U;
    if (!cache.readFresh(eventTimeUs, maxAgeUs, sampleAdc, sampleSequence)
        || (hasLastAdcSequence && sampleSequence == lastAdcSequence))
    {
      reset();
      return false;
    }

    const bool completed = addSample(callbackToken, sampleAngle, sampleAdc,
                                      multiplier, pseudoMapAdc);
    // addSample() returns false for a valid first (TDC) sample as well as for
    // rejected events. Record the sequence only while the scheduler accepted
    // the event; a rejected event resets the scheduler and must not be cached.
    if (acquisition.scheduler.hasPendingSample
        || acquisition.scheduler.lastSampleAngle == sampleAngle)
    {
      lastAdcSequence = sampleSequence;
      hasLastAdcSequence = true;
    }
    return completed;
  }
};

} // namespace pseudo_map
