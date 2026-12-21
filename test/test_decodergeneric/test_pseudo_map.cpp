#include <unity.h>
#include "../test_utils.h"
#include "src/controllers/sensors/pseudo_map.h"

static void test_next_sample_angle_and_delay(void)
{
  uint16_t target = 999U;
  uint32_t delay = 999U;

  TEST_ASSERT_TRUE(pseudo_map::nextSample(target, delay, 0, 36000U));
  TEST_ASSERT_EQUAL_UINT16(140U, target);
  TEST_ASSERT_EQUAL_UINT32(14000U, delay);

  TEST_ASSERT_TRUE(pseudo_map::nextSample(target, delay, 140, 36000U));
  TEST_ASSERT_EQUAL_UINT16(0U, target);
  TEST_ASSERT_EQUAL_UINT32(22000U, delay);

  TEST_ASSERT_TRUE(pseudo_map::nextSample(target, delay, 200, 36000U));
  TEST_ASSERT_EQUAL_UINT16(0U, target);
  TEST_ASSERT_EQUAL_UINT32(16000U, delay);

  // Two-stroke crank angle sources may report either 360- or 720-degree ranges.
  TEST_ASSERT_TRUE(pseudo_map::nextSample(target, delay, 720, 36000U));
  TEST_ASSERT_EQUAL_UINT16(140U, target);
  TEST_ASSERT_EQUAL_UINT32(14000U, delay);

  TEST_ASSERT_TRUE(pseudo_map::nextSample(target, delay, 359, 36000U));
  TEST_ASSERT_EQUAL_UINT16(0U, target);
  TEST_ASSERT_EQUAL_UINT32(100U, delay);

  TEST_ASSERT_TRUE(pseudo_map::nextSample(target, delay, 460, 36000U));
  TEST_ASSERT_EQUAL_UINT16(140U, target);
  TEST_ASSERT_EQUAL_UINT32(4000U, delay);

  TEST_ASSERT_TRUE(pseudo_map::nextSample(target, delay, -10, 36000U));
  TEST_ASSERT_EQUAL_UINT16(0U, target);
  TEST_ASSERT_EQUAL_UINT32(1000U, delay);

  // Decoder crank angles include the configured trigger tooth offset.
  TEST_ASSERT_TRUE(pseudo_map::nextSample(target, delay, 90, 36000U, 90));
  TEST_ASSERT_EQUAL_UINT16(140U, target);
  TEST_ASSERT_EQUAL_UINT32(14000U, delay);

  TEST_ASSERT_TRUE(pseudo_map::nextSample(target, delay, 230, 36000U, 90));
  TEST_ASSERT_EQUAL_UINT16(0U, target);
  TEST_ASSERT_EQUAL_UINT32(22000U, delay);

  TEST_ASSERT_TRUE(pseudo_map::nextSample(target, delay, -270, 36000U, 90));
  TEST_ASSERT_EQUAL_UINT16(140U, target);
  TEST_ASSERT_EQUAL_UINT32(14000U, delay);
}

static void test_exact_angle_sampling_events(void)
{
  uint16_t target = 999U;
  uint32_t delay = 999U;

  // At TDC, take the minimum sample immediately when it has not been taken.
  TEST_ASSERT_TRUE(pseudo_map::nextSampleEvent(target, delay, 0, 36000U, 0, UINT16_MAX));
  TEST_ASSERT_EQUAL_UINT16(0U, target);
  TEST_ASSERT_EQUAL_UINT32(0U, delay);

  // Once TDC was sampled, do not schedule it repeatedly at the same angle.
  TEST_ASSERT_TRUE(pseudo_map::nextSampleEvent(target, delay, 0, 36000U, 0, 0U));
  TEST_ASSERT_EQUAL_UINT16(140U, target);
  TEST_ASSERT_EQUAL_UINT32(14000U, delay);

  // The 140-degree maximum sample is also immediate when reached exactly.
  TEST_ASSERT_TRUE(pseudo_map::nextSampleEvent(target, delay, 140, 36000U, 0, 0U));
  TEST_ASSERT_EQUAL_UINT16(140U, target);
  TEST_ASSERT_EQUAL_UINT32(0U, delay);

  // After sampling 140 degrees, the next event is the following TDC.
  TEST_ASSERT_TRUE(pseudo_map::nextSampleEvent(target, delay, 140, 36000U, 0, 140U));
  TEST_ASSERT_EQUAL_UINT16(0U, target);
  TEST_ASSERT_EQUAL_UINT32(22000U, delay);

  // Exact-angle detection is relative to the configured trigger offset.
  TEST_ASSERT_TRUE(pseudo_map::nextSampleEvent(target, delay, 230, 36000U, 90, 0U));
  TEST_ASSERT_EQUAL_UINT16(140U, target);
  TEST_ASSERT_EQUAL_UINT32(0U, delay);
}

static void test_scheduler_state_and_reset(void)
{
  pseudo_map::scheduler_t scheduler;
  uint16_t target = 999U;
  uint32_t delay = 999U;

  TEST_ASSERT_TRUE(scheduler.next(target, delay, 0, 36000U, 0));
  TEST_ASSERT_EQUAL_UINT16(0U, target);
  TEST_ASSERT_EQUAL_UINT32(0U, delay);
  // A second timer event cannot be armed while the ADC sample is pending.
  TEST_ASSERT_FALSE(scheduler.next(target, delay, 0, 36000U, 0));
  TEST_ASSERT_FALSE(scheduler.markSampled(140U));
  TEST_ASSERT_TRUE(scheduler.next(target, delay, 0, 36000U, 0));
  TEST_ASSERT_EQUAL_UINT16(0U, target);
  TEST_ASSERT_TRUE(scheduler.markSampled(target));

  TEST_ASSERT_TRUE(scheduler.next(target, delay, 0, 36000U, 0));
  TEST_ASSERT_EQUAL_UINT16(140U, target);
  TEST_ASSERT_EQUAL_UINT32(14000U, delay);
  TEST_ASSERT_TRUE(scheduler.markSampled(target));

  TEST_ASSERT_TRUE(scheduler.next(target, delay, 140, 36000U, 0));
  TEST_ASSERT_EQUAL_UINT16(0U, target);
  TEST_ASSERT_EQUAL_UINT32(22000U, delay);

  scheduler.reset();
  TEST_ASSERT_TRUE(scheduler.next(target, delay, 0, 36000U, 0));
  TEST_ASSERT_EQUAL_UINT16(0U, target);
  TEST_ASSERT_EQUAL_UINT32(0U, delay);

  TEST_ASSERT_FALSE(scheduler.markSampled(90U));
  TEST_ASSERT_TRUE(scheduler.next(target, delay, 0, 36000U, 0));
  TEST_ASSERT_EQUAL_UINT16(0U, target);
  TEST_ASSERT_EQUAL_UINT32(0U, delay);
}

static void test_acquisition_keeps_scheduler_and_pair_in_sync(void)
{
  pseudo_map::acquisition_t acquisition;
  uint16_t target = 999U;
  uint32_t delay = 999U;
  uint16_t pseudoMapAdc = 77U;

  TEST_ASSERT_TRUE(acquisition.next(target, delay, 0, 36000U, 0));
  TEST_ASSERT_EQUAL_UINT16(0U, target);
  TEST_ASSERT_FALSE(acquisition.addSample(140U, 200U, 3U, pseudoMapAdc));
  TEST_ASSERT_EQUAL_UINT16(77U, pseudoMapAdc);

  // A rejected completion resets both state machines; a fresh TDC starts a
  // new valid pair rather than combining with an earlier sample.
  TEST_ASSERT_TRUE(acquisition.next(target, delay, 0, 36000U, 0));
  TEST_ASSERT_EQUAL_UINT16(0U, target);
  TEST_ASSERT_FALSE(acquisition.addSample(0U, 200U, 3U, pseudoMapAdc));
  TEST_ASSERT_TRUE(acquisition.next(target, delay, 0, 36000U, 0));
  TEST_ASSERT_EQUAL_UINT16(140U, target);
  TEST_ASSERT_TRUE(acquisition.addSample(140U, 400U, 3U, pseudoMapAdc));
  TEST_ASSERT_EQUAL_UINT16(600U, pseudoMapAdc);

  // After the maximum sample, the next TDC begins the next pressure cycle.
  TEST_ASSERT_TRUE(acquisition.next(target, delay, 140, 36000U, 0));
  TEST_ASSERT_EQUAL_UINT16(0U, target);
  TEST_ASSERT_FALSE(acquisition.addSample(0U, 200U, 3U, pseudoMapAdc));
  TEST_ASSERT_TRUE(acquisition.next(target, delay, 0, 36000U, 0));
  TEST_ASSERT_EQUAL_UINT16(140U, target);
  TEST_ASSERT_TRUE(acquisition.addSample(140U, 400U, 3U, pseudoMapAdc));
  TEST_ASSERT_EQUAL_UINT16(600U, pseudoMapAdc);

  acquisition.reset();
  TEST_ASSERT_TRUE(acquisition.next(target, delay, 0, 36000U, 0));
  TEST_ASSERT_EQUAL_UINT16(0U, target);
}

static void test_acquisition_resets_when_speed_becomes_unknown(void)
{
  pseudo_map::acquisition_t acquisition;
  uint16_t target = 999U;
  uint32_t delay = 999U;
  uint16_t pseudoMapAdc = 55U;

  // Losing speed while a timer event is pending cancels that event.
  TEST_ASSERT_TRUE(acquisition.next(target, delay, 0, 36000U, 0));
  TEST_ASSERT_EQUAL_UINT16(0U, target);
  TEST_ASSERT_FALSE(acquisition.next(target, delay, 0, 0U, 0));
  TEST_ASSERT_FALSE(acquisition.addSample(0U, 200U, 3U, pseudoMapAdc));
  TEST_ASSERT_EQUAL_UINT16(55U, pseudoMapAdc);

  // Start a pair with a valid minimum-pressure sample after speed recovers.
  TEST_ASSERT_TRUE(acquisition.next(target, delay, 0, 36000U, 0));
  TEST_ASSERT_EQUAL_UINT16(0U, target);
  TEST_ASSERT_FALSE(acquisition.addSample(0U, 200U, 3U, pseudoMapAdc));

  // Losing the speed estimate after the first ADC sample invalidates the pair.
  TEST_ASSERT_FALSE(acquisition.next(target, delay, 140, 0U, 0));
  TEST_ASSERT_FALSE(acquisition.addSample(140U, 400U, 3U, pseudoMapAdc));
  TEST_ASSERT_EQUAL_UINT16(55U, pseudoMapAdc);

  // Recovery starts with a fresh TDC sample, never the stale pre-loss pair.
  TEST_ASSERT_TRUE(acquisition.next(target, delay, 0, 36000U, 0));
  TEST_ASSERT_EQUAL_UINT16(0U, target);
  TEST_ASSERT_FALSE(acquisition.addSample(0U, 250U, 3U, pseudoMapAdc));
  TEST_ASSERT_TRUE(acquisition.next(target, delay, 0, 36000U, 0));
  TEST_ASSERT_EQUAL_UINT16(140U, target);
  TEST_ASSERT_TRUE(acquisition.addSample(140U, 450U, 3U, pseudoMapAdc));
  TEST_ASSERT_EQUAL_UINT16(600U, pseudoMapAdc);
}

static void test_next_sample_rejects_unknown_speed(void)
{
  uint16_t target = 123U;
  uint32_t delay = 456U;
  TEST_ASSERT_FALSE(pseudo_map::nextSample(target, delay, 45, 0U));
  TEST_ASSERT_EQUAL_UINT16(123U, target);
  TEST_ASSERT_EQUAL_UINT32(456U, delay);
}

static void test_adc_multiplier_and_saturation(void)
{
  TEST_ASSERT_EQUAL_UINT16(600U, pseudo_map::calculateAdc(200U, 400U, 3U));
  TEST_ASSERT_EQUAL_UINT16(1023U, pseudo_map::calculateAdc(100U, 600U, 3U));
  // The largest 16-bit multiplier must saturate without overflowing the
  // intermediate arithmetic.
  TEST_ASSERT_EQUAL_UINT16(1023U, pseudo_map::calculateAdc(0U, 1023U, UINT16_MAX));
  TEST_ASSERT_EQUAL_UINT16(1023U, pseudo_map::calculateAdc(1022U, 1023U, UINT16_MAX));
  TEST_ASSERT_EQUAL_UINT16(0U, pseudo_map::calculateAdc(600U, 100U, 3U));
  TEST_ASSERT_EQUAL_UINT16(0U, pseudo_map::calculateAdc(1024U, 1024U, 3U));
  TEST_ASSERT_EQUAL_UINT16(0U, pseudo_map::calculateAdc(100U, 200U, 0U));
}

static void test_sample_pair_requires_tdc_before_140(void)
{
  pseudo_map::sample_pair_t pair;
  uint16_t result = 77U;

  TEST_ASSERT_FALSE(pair.add(140U, 500U, 3U, result));
  TEST_ASSERT_EQUAL_UINT16(77U, result);

  TEST_ASSERT_FALSE(pair.add(0U, 600U, 3U, result));
  TEST_ASSERT_FALSE(pair.add(140U, 500U, 3U, result));

  TEST_ASSERT_FALSE(pair.add(0U, 200U, 3U, result));
  TEST_ASSERT_TRUE(pair.add(140U, 400U, 3U, result));
  TEST_ASSERT_EQUAL_UINT16(600U, result);

  // A completed pair cannot be reused for a second maximum sample.
  TEST_ASSERT_FALSE(pair.add(140U, 500U, 3U, result));
}

static void test_interrupted_pair_is_discarded(void)
{
  pseudo_map::sample_pair_t pair;
  uint16_t result = 42U;

  TEST_ASSERT_FALSE(pair.add(0U, 100U, 3U, result));
  TEST_ASSERT_FALSE(pair.add(90U, 200U, 3U, result));
  TEST_ASSERT_FALSE(pair.add(140U, 300U, 3U, result));
  TEST_ASSERT_EQUAL_UINT16(42U, result);

  TEST_ASSERT_FALSE(pair.add(0U, 100U, 3U, result));
  TEST_ASSERT_FALSE(pair.add(140U, 1024U, 3U, result));
  TEST_ASSERT_FALSE(pair.add(140U, 300U, 3U, result));
  TEST_ASSERT_EQUAL_UINT16(42U, result);
}

static void test_new_tdc_restarts_incomplete_pair(void)
{
  pseudo_map::sample_pair_t pair;
  uint16_t result = 0U;

  TEST_ASSERT_FALSE(pair.add(0U, 100U, 3U, result));
  TEST_ASSERT_FALSE(pair.add(0U, 300U, 3U, result));
  TEST_ASSERT_TRUE(pair.add(140U, 500U, 3U, result));
  TEST_ASSERT_EQUAL_UINT16(600U, result);
}

static void test_sample_pair_rejects_negative_delta_and_recovers(void)
{
  pseudo_map::sample_pair_t pair;
  uint16_t result = 321U;

  TEST_ASSERT_FALSE(pair.add(0U, 500U, 3U, result));
  TEST_ASSERT_FALSE(pair.add(140U, 499U, 3U, result));
  TEST_ASSERT_EQUAL_UINT16(321U, result);

  TEST_ASSERT_FALSE(pair.add(0U, 200U, 3U, result));
  TEST_ASSERT_TRUE(pair.add(140U, 200U, 3U, result));
  TEST_ASSERT_EQUAL_UINT16(0U, result);
}

static void test_narrow_timer_delay_chunking(void)
{
  uint32_t interval = 111U;
  uint32_t remaining = 222U;

  TEST_ASSERT_TRUE(pseudo_map::nextTimerInterval(150000U, 65535U, interval, remaining));
  TEST_ASSERT_EQUAL_UINT32(65535U, interval);
  TEST_ASSERT_EQUAL_UINT32(84465U, remaining);

  TEST_ASSERT_TRUE(pseudo_map::nextTimerInterval(84465U, 65535U, interval, remaining));
  TEST_ASSERT_EQUAL_UINT32(65535U, interval);
  TEST_ASSERT_EQUAL_UINT32(18930U, remaining);

  TEST_ASSERT_TRUE(pseudo_map::nextTimerInterval(18930U, 65535U, interval, remaining));
  TEST_ASSERT_EQUAL_UINT32(18930U, interval);
  TEST_ASSERT_EQUAL_UINT32(0U, remaining);

  TEST_ASSERT_TRUE(pseudo_map::nextTimerInterval(UINT32_MAX, 1U, interval, remaining));
  TEST_ASSERT_EQUAL_UINT32(1U, interval);
  TEST_ASSERT_EQUAL_UINT32(UINT32_MAX - 1U, remaining);

  // Invalid requests leave output arguments unchanged.
  interval = 111U;
  remaining = 222U;
  TEST_ASSERT_FALSE(pseudo_map::nextTimerInterval(0U, 65535U, interval, remaining));
  TEST_ASSERT_EQUAL_UINT32(111U, interval);
  TEST_ASSERT_EQUAL_UINT32(222U, remaining);
  TEST_ASSERT_FALSE(pseudo_map::nextTimerInterval(10U, 0U, interval, remaining));
  TEST_ASSERT_EQUAL_UINT32(111U, interval);
  TEST_ASSERT_EQUAL_UINT32(222U, remaining);
}

static void test_timer_countdown_chunks_and_cancels(void)
{
  pseudo_map::timer_countdown_t timer;
  uint32_t interval = 0U;

  TEST_ASSERT_TRUE(timer.start(150000U, 65535U, interval));
  TEST_ASSERT_TRUE(timer.active);
  TEST_ASSERT_EQUAL_UINT32(65535U, interval);
  TEST_ASSERT_EQUAL_UINT32(84465U, timer.remainingUs);

  TEST_ASSERT_FALSE(timer.advance(65535U, interval));
  TEST_ASSERT_EQUAL_UINT32(65535U, interval);
  TEST_ASSERT_EQUAL_UINT32(18930U, timer.remainingUs);

  TEST_ASSERT_FALSE(timer.advance(65535U, interval));
  TEST_ASSERT_EQUAL_UINT32(18930U, interval);
  TEST_ASSERT_EQUAL_UINT32(0U, timer.remainingUs);
  TEST_ASSERT_TRUE(timer.active);

  TEST_ASSERT_TRUE(timer.advance(65535U, interval));
  TEST_ASSERT_FALSE(timer.active);
  TEST_ASSERT_FALSE(timer.advance(65535U, interval));

  TEST_ASSERT_TRUE(timer.start(UINT32_MAX, 65535U, interval));
  TEST_ASSERT_EQUAL_UINT32(65535U, interval);
  timer.cancel();
  TEST_ASSERT_FALSE(timer.active);
  TEST_ASSERT_EQUAL_UINT32(0U, timer.remainingUs);
  TEST_ASSERT_FALSE(timer.advance(65535U, interval));

  // Invalid starts cancel stale countdown state.
  TEST_ASSERT_TRUE(timer.start(100U, 50U, interval));
  TEST_ASSERT_FALSE(timer.start(0U, 50U, interval));
  TEST_ASSERT_FALSE(timer.active);
  TEST_ASSERT_FALSE(timer.start(100U, 0U, interval));
  TEST_ASSERT_FALSE(timer.active);
}

static void test_timed_acquisition_orchestrates_events(void)
{
  pseudo_map::timed_acquisition_t timed;
  uint16_t target = UINT16_MAX;
  uint32_t interval = UINT32_MAX;
  uint16_t pseudoMapAdc = 17U;

  // At TDC the first event is immediate and requires no timer programming.
  TEST_ASSERT_TRUE(timed.schedule(target, interval, 0, 36000U, 0, 65535U));
  TEST_ASSERT_EQUAL_UINT16(0U, target);
  TEST_ASSERT_EQUAL_UINT32(0U, interval);
  TEST_ASSERT_FALSE(timed.addSample(0U, 200U, 3U, pseudoMapAdc));

  // The next event is 140 degrees later and is represented by the timer.
  TEST_ASSERT_TRUE(timed.schedule(target, interval, 0, 36000U, 0, 65535U));
  TEST_ASSERT_EQUAL_UINT16(140U, target);
  TEST_ASSERT_EQUAL_UINT32(14000U, interval);
  // A delay shorter than the counter range completes on the first expiry.
  TEST_ASSERT_TRUE(timed.onTimer(interval));
  TEST_ASSERT_FALSE(timed.onTimer(interval));

  TEST_ASSERT_TRUE(timed.addSample(140U, 400U, 3U, pseudoMapAdc));
  TEST_ASSERT_EQUAL_UINT16(600U, pseudoMapAdc);

  // A zero timer limit is rejected and cancels any outstanding state.
  TEST_ASSERT_FALSE(timed.schedule(target, interval, 140, 36000U, 0, 0U));
  TEST_ASSERT_FALSE(timed.timer.active);
}

static void test_timed_acquisition_long_delay_uses_timer_chunks(void)
{
  pseudo_map::timed_acquisition_t timed;
  uint16_t target = UINT16_MAX;
  uint32_t interval = 0U;
  uint16_t pseudoMapAdc = 9U;

  // Complete the immediate TDC sample first.
  TEST_ASSERT_TRUE(timed.schedule(target, interval, 0, 360000U, 0, 65535U));
  TEST_ASSERT_EQUAL_UINT16(0U, target);
  TEST_ASSERT_EQUAL_UINT32(0U, interval);
  TEST_ASSERT_FALSE(timed.addSample(0U, 200U, 3U, pseudoMapAdc));

  // 140 degrees at this speed is 140000 us, requiring three timer arms.
  TEST_ASSERT_TRUE(timed.schedule(target, interval, 0, 360000U, 0, 65535U));
  TEST_ASSERT_EQUAL_UINT16(140U, target);
  TEST_ASSERT_EQUAL_UINT32(65535U, interval);
  TEST_ASSERT_FALSE(timed.onTimer(interval));
  TEST_ASSERT_EQUAL_UINT32(65535U, interval);
  TEST_ASSERT_FALSE(timed.onTimer(interval));
  TEST_ASSERT_EQUAL_UINT32(8930U, interval);
  TEST_ASSERT_TRUE(timed.onTimer(interval));
  TEST_ASSERT_FALSE(timed.onTimer(interval));

  TEST_ASSERT_TRUE(timed.addSample(140U, 400U, 3U, pseudoMapAdc));
  TEST_ASSERT_EQUAL_UINT16(600U, pseudoMapAdc);
  TEST_ASSERT_FALSE(timed.timer.active);
}

static void test_timed_acquisition_rejects_early_and_stale_samples(void)
{
  pseudo_map::timed_acquisition_t timed;
  uint16_t target = UINT16_MAX;
  uint32_t interval = 0U;
  uint16_t pseudoMapAdc = 77U;

  // Schedule TDC immediately, then accept exactly one conversion.
  TEST_ASSERT_TRUE(timed.schedule(target, interval, 0, 36000U, 0, 65535U));
  TEST_ASSERT_TRUE(timed.eventReady);
  TEST_ASSERT_FALSE(timed.addSample(0U, 200U, 3U, pseudoMapAdc));
  TEST_ASSERT_FALSE(timed.eventReady);

  // A callback arriving before its 140-degree timer expires is stale.
  TEST_ASSERT_TRUE(timed.schedule(target, interval, 0, 36000U, 0, 65535U));
  TEST_ASSERT_TRUE(timed.timer.active);
  TEST_ASSERT_FALSE(timed.addSample(140U, 400U, 3U, pseudoMapAdc));
  TEST_ASSERT_FALSE(timed.timer.active);
  TEST_ASSERT_FALSE(timed.acquisition.scheduler.hasPendingSample);

  // Start a fresh pair and reject an out-of-range ADC callback.
  TEST_ASSERT_TRUE(timed.schedule(target, interval, 0, 36000U, 0, 65535U));
  TEST_ASSERT_FALSE(timed.addSample(0U, 200U, 3U, pseudoMapAdc));
  TEST_ASSERT_TRUE(timed.schedule(target, interval, 0, 36000U, 0, 65535U));
  TEST_ASSERT_TRUE(timed.onTimer(interval));
  TEST_ASSERT_FALSE(timed.addSample(140U, 1024U, 3U, pseudoMapAdc));
  TEST_ASSERT_FALSE(timed.eventReady);
  TEST_ASSERT_FALSE(timed.acquisition.scheduler.hasPendingSample);
  TEST_ASSERT_EQUAL_UINT16(77U, pseudoMapAdc);
}

static void test_timed_acquisition_ignores_callbacks_from_old_generation(void)
{
  pseudo_map::timed_acquisition_t timed;
  uint16_t target = UINT16_MAX;
  uint32_t interval = 0U;
  uint16_t pseudoMapAdc = 91U;
  uint16_t oldToken = 0U;
  uint16_t currentToken = 0U;

  // Capture the callback token for a TDC event and consume it.
  TEST_ASSERT_TRUE(timed.schedule(target, interval, 0, 36000U, 0,
                                  65535U, &oldToken));
  TEST_ASSERT_FALSE(timed.addSample(oldToken, 0U, 200U, 3U, pseudoMapAdc));

  // Arm the 140-degree event, then simulate a stop/restart before its IRQ.
  TEST_ASSERT_TRUE(timed.schedule(target, interval, 0, 36000U, 0,
                                  65535U, &oldToken));
  TEST_ASSERT_TRUE(timed.timer.active);
  timed.reset();
  TEST_ASSERT_TRUE(timed.schedule(target, interval, 0, 36000U, 0,
                                  65535U, &currentToken));
  TEST_ASSERT_TRUE(timed.eventReady);

  // The old timer and ADC callbacks must not expire or reset the new event.
  TEST_ASSERT_FALSE(timed.onTimer(oldToken, interval));
  TEST_ASSERT_TRUE(timed.eventReady);
  TEST_ASSERT_FALSE(timed.addSample(oldToken, 0U, 300U, 3U, pseudoMapAdc));
  TEST_ASSERT_TRUE(timed.eventReady);
  TEST_ASSERT_FALSE(timed.addSample(currentToken, 0U, 200U, 3U, pseudoMapAdc));
  TEST_ASSERT_FALSE(timed.eventReady);
  TEST_ASSERT_EQUAL_UINT16(91U, pseudoMapAdc);
}

static void test_timed_acquisition_requires_fresh_adc_snapshot(void)
{
  pseudo_map::timed_acquisition_t timed;
  pseudo_map::adc_sample_cache_t cache;
  uint16_t target = UINT16_MAX;
  uint32_t interval = 0U;
  uint16_t result = 77U;
  uint32_t sequence = 0U;
  uint32_t token = 0U;

  // First TDC event is immediate; the cache timestamp must be close enough
  // to the event timestamp, not merely valid at some earlier point.
  TEST_ASSERT_TRUE(cache.publish(200U, 1000U));
  TEST_ASSERT_TRUE(timed.schedule(target, interval, 0, 36000U, 0,
                                  65535U, &token));
  TEST_ASSERT_FALSE(timed.addFreshSample(token, 0U, cache, 1051U, 50U,
                                         3U, result, sequence));
  TEST_ASSERT_EQUAL_UINT16(77U, result);
  TEST_ASSERT_EQUAL_UINT32(888U, sequence);

  // A fresh TDC sample starts the pair. Reusing the same buffered conversion
  // at 140 degrees must be rejected even if it remains inside maxAgeUs.
  TEST_ASSERT_TRUE(cache.publish(200U, 2000U));
  TEST_ASSERT_TRUE(timed.schedule(target, interval, 0, 36000U, 0,
                                  65535U, &token));
  TEST_ASSERT_FALSE(timed.addFreshSample(token, 0U, cache, 2000U, 10U,
                                         3U, result, sequence));
  TEST_ASSERT_TRUE(timed.schedule(target, interval, 0, 36000U, 0,
                                  65535U, &token));
  TEST_ASSERT_TRUE(timed.onTimer(token, interval));
  TEST_ASSERT_FALSE(timed.addFreshSample(token, 140U, cache, 2005U, 10U,
                                         3U, result, sequence));
  TEST_ASSERT_FALSE(timed.acquisition.scheduler.hasPendingSample);
  TEST_ASSERT_FALSE(timed.eventReady);
  TEST_ASSERT_EQUAL_UINT16(77U, result);

  // Reset must not make the last DMA conversion eligible again.
  timed.reset();
  TEST_ASSERT_TRUE(timed.schedule(target, interval, 0, 36000U, 0,
                                  65535U, &token));
  TEST_ASSERT_FALSE(timed.addFreshSample(token, 0U, cache, 2010U, 20U,
                                         3U, result, sequence));
  TEST_ASSERT_FALSE(timed.acquisition.samples.hasMinimum);

  // New conversions at both events complete a pair and advance the sequence.
  TEST_ASSERT_TRUE(cache.publish(200U, 3000U));
  TEST_ASSERT_TRUE(timed.schedule(target, interval, 0, 36000U, 0,
                                  65535U, &token));
  TEST_ASSERT_FALSE(timed.addFreshSample(token, 0U, cache, 3000U, 10U,
                                         3U, result, sequence));
  TEST_ASSERT_TRUE(timed.schedule(target, interval, 0, 36000U, 0,
                                  65535U, &token));
  TEST_ASSERT_TRUE(timed.onTimer(token, interval));
  TEST_ASSERT_FALSE(timed.addFreshSample(token, 140U, cache, 3005U, 10U,
                                         3U, result, sequence));

  // A fresh pair after the rejected reused conversion completes normally.
  TEST_ASSERT_TRUE(cache.publish(200U, 4000U));
  TEST_ASSERT_TRUE(timed.schedule(target, interval, 0, 36000U, 0,
                                  65535U, &token));
  TEST_ASSERT_FALSE(timed.addFreshSample(token, 0U, cache, 4000U, 10U,
                                         3U, result, sequence));
  TEST_ASSERT_TRUE(timed.schedule(target, interval, 0, 36000U, 0,
                                  65535U, &token));
  TEST_ASSERT_TRUE(timed.onTimer(token, interval));
  TEST_ASSERT_TRUE(cache.publish(400U, 5000U));
  TEST_ASSERT_TRUE(timed.addFreshSample(token, 140U, cache, 5000U, 10U,
                                        3U, result, sequence));
  TEST_ASSERT_EQUAL_UINT16(600U, result);
  TEST_ASSERT_EQUAL_UINT32(5U, sequence);
}

static void test_adc_sample_cache_enforces_freshness_and_wraparound(void)
{
  pseudo_map::adc_sample_cache_t cache;
  uint16_t adc = 777U;
  uint32_t sequence = 888U;

  TEST_ASSERT_FALSE(cache.readFresh(1000U, 100U, adc, sequence));
  TEST_ASSERT_FALSE(cache.publish(1024U, 900U));
  TEST_ASSERT_FALSE(cache.readFresh(1000U, 100U, adc, sequence));

  TEST_ASSERT_TRUE(cache.publish(512U, 900U));
  TEST_ASSERT_TRUE(cache.readFresh(1000U, 100U, adc, sequence));
  TEST_ASSERT_EQUAL_UINT16(512U, adc);
  TEST_ASSERT_EQUAL_UINT32(1U, sequence);

  // Age exactly at the configured limit is accepted; one microsecond older
  // is rejected without modifying caller outputs.
  TEST_ASSERT_TRUE(cache.readFresh(1000U, 100U, adc, sequence));
  TEST_ASSERT_FALSE(cache.readFresh(1001U, 100U, adc, sequence));
  TEST_ASSERT_EQUAL_UINT16(512U, adc);
  TEST_ASSERT_EQUAL_UINT16(1U, sequence);

  TEST_ASSERT_TRUE(cache.publish(600U, 1100U));
  TEST_ASSERT_TRUE(cache.readFresh(1100U, 0U, adc, sequence));
  TEST_ASSERT_EQUAL_UINT16(600U, adc);
  TEST_ASSERT_EQUAL_UINT32(2U, sequence);

  // Unsigned subtraction handles a timestamp crossing UINT32_MAX.
  TEST_ASSERT_TRUE(cache.publish(700U, UINT32_MAX - 5U));
  TEST_ASSERT_TRUE(cache.readFresh(4U, 10U, adc, sequence));
  TEST_ASSERT_EQUAL_UINT16(700U, adc);
  TEST_ASSERT_FALSE(cache.readFresh(5U, 10U, adc, sequence));

  // Ambiguous ages >= 2^31 are rejected.
  TEST_ASSERT_FALSE(cache.readFresh(4U, 0x80000000UL, adc, sequence));
  cache.invalidate();
  TEST_ASSERT_FALSE(cache.readFresh(4U, 10U, adc, sequence));
}

static void test_next_sample_handles_maximum_revolution_time(void)
{
  uint16_t target = UINT16_MAX;
  uint32_t delay = 0U;

  TEST_ASSERT_TRUE(pseudo_map::nextSample(target, delay, 0, UINT32_MAX));
  TEST_ASSERT_EQUAL_UINT16(140U, target);
  TEST_ASSERT_EQUAL_UINT32(1670265059U, delay);
}

void testPseudoMapCore(void)
{
  SET_UNITY_FILENAME() {
    RUN_TEST_P(test_next_sample_angle_and_delay);
    RUN_TEST_P(test_next_sample_rejects_unknown_speed);
    RUN_TEST_P(test_scheduler_state_and_reset);
    RUN_TEST_P(test_acquisition_keeps_scheduler_and_pair_in_sync);
    RUN_TEST_P(test_acquisition_resets_when_speed_becomes_unknown);
    RUN_TEST_P(test_exact_angle_sampling_events);
    RUN_TEST_P(test_adc_multiplier_and_saturation);
    RUN_TEST_P(test_sample_pair_requires_tdc_before_140);
    RUN_TEST_P(test_new_tdc_restarts_incomplete_pair);
    RUN_TEST_P(test_sample_pair_rejects_negative_delta_and_recovers);
    RUN_TEST_P(test_timed_acquisition_requires_fresh_adc_snapshot);\n    RUN_TEST_P(test_adc_sample_cache_enforces_freshness_and_wraparound);\n    RUN_TEST_P(test_next_sample_handles_maximum_revolution_time);
    RUN_TEST_P(test_narrow_timer_delay_chunking);
    RUN_TEST_P(test_timer_countdown_chunks_and_cancels);
    RUN_TEST_P(test_timed_acquisition_orchestrates_events);
    RUN_TEST_P(test_timed_acquisition_long_delay_uses_timer_chunks);
    RUN_TEST_P(test_timed_acquisition_rejects_early_and_stale_samples);
    RUN_TEST_P(test_timed_acquisition_ignores_callbacks_from_old_generation);
    RUN_TEST_P(test_interrupted_pair_is_discarded);
  }
}
