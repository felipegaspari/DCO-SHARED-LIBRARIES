#ifndef __AUTOTUNE_SEARCH_IMPL_H__
#define __AUTOTUNE_SEARCH_IMPL_H__

#include "autotune.h"
#include <math.h>

#define FREQ_TRACE_AMP_GEOM_GRID 1
constexpr uint32_t kFreqTraceAmpGeomGridMagic = 0x414D4747u;  // 'AMGG'
const uint32_t kFreqTraceAmpGeomGridBuilder = kFreqTraceAmpGeomGridMagic;

// =============================================================================
// Search State & Internal Telemetry
// =============================================================================

static float g_lastFreqBisectGapUs  = kGapTimeoutSentinel;
static int   g_lastFreqBisectProbes = 0;
static int   g_lastSettleChecks     = 0;
static bool  g_lastDutyUnsettled    = false;
static float g_lastAmp0ScanSeedHz   = 0.0f;

// Forward internal declarations
static float freq_trace_guess(const float *xs, const float *ys, int count, float x);
static float amp0_fit_freq(const float *amps, const float *freqs, int count);
static float freq_trace_power_seed(const float *freqs, const float *amps, int count, float ampTarget);
static String freq_trace_quality(float gapUs, float freqHz, int probes, int settleChecks);

// =============================================================================
// Curve Fitting & Math Interpolation Utilities
// =============================================================================

float linearInterpolation(float x0, float y0, float x1, float y1, float x) {
  if (x0 == x1) return y0;
  float m = (y1 - y0) / (x1 - x0);
  return y0 + m * (x - x0);
}

float quadraticInterpolation(float x0, float y0, float x1, float y1, float x2, float y2, float x) {
  float denom = (x0 - x1) * (x0 - x2) * (x1 - x2);
  if (fabsf(denom) < 1e-9f) return y0;
  float a = (x2 * (y1 - y0) + x1 * (y0 - y2) + x0 * (y2 - y1)) / denom;
  float b = (x2 * x2 * (y0 - y1) + x1 * x1 * (y2 - y0) + x0 * x0 * (y1 - y2)) / denom;
  float c = (x1 * x2 * (x1 - x2) * y0 + x2 * x0 * (x2 - x0) * y1 + x0 * x1 * (x0 - x1) * y2) / denom;
  return a * x * x + b * x + c;
}

uint16_t logarithmicInterpolation(float x0, float y0, float x1, float y1, float x) {
  if (x0 <= 0.0f || x1 <= 0.0f || x <= 0.0f || x0 == x1) return 0;
  float a = (y1 - y0) / (logf(x1) - logf(x0));
  float b = y0 - a * logf(x0);
  return (uint16_t)roundf(a * logf(x) + b);
}

double expInterpolationSolveY(double x, double x0, double x1, double y0, double y1) {
  if (x0 <= 0.0 || x1 <= 0.0 || y0 <= 0.0 || y1 <= 0.0 || x0 == x1) return NAN;
  double log_y0 = log(y0);
  double log_y1 = log(y1);
  return exp(log_y0 + (log_y1 - log_y0) * (x - x0) / (x1 - x0));
}

static constexpr float kGuessMinSpread = 0.10f;

// Least-squares quadratic through 4+ points
static float lsq_quadratic(const float *xs, const float *ys, const int *idx, int n, float targetX) {
  double s0 = (double)n;
  double s1 = 0.0, s2 = 0.0, s3 = 0.0, s4 = 0.0;
  double t0 = 0.0, t1 = 0.0, t2 = 0.0;

  for (int k = 0; k < n; ++k) {
    const double u  = (double)xs[idx[k]] - (double)targetX;
    const double u2 = u * u;
    const double y  = (double)ys[idx[k]];
    s1 += u;   s2 += u2;   s3 += u2 * u;   s4 += u2 * u2;
    t0 += y;   t1 += u * y; t2 += u2 * y;
  }

  const double det = s0 * (s2 * s4 - s3 * s3)
                   - s1 * (s1 * s4 - s3 * s2)
                   + s2 * (s1 * s3 - s2 * s2);

  const double scale = s2 / (double)n;
  if (!(det > 1e-9 * scale * scale * scale)) return NAN;

  return (float)((t0 * (s2 * s4 - s3 * s3)
                - s1 * (t1 * s4 - s3 * t2)
                + s2 * (t1 * s3 - s2 * t2)) / det);
}

static float extrapolate_amp_for_freq(int nPoints, float x1, float y1, float x2, float y2, float x3, float y3, float targetX) {
  if (nPoints >= 3) return quadraticInterpolation(x3, y3, x2, y2, x1, y1, targetX);
  if (nPoints == 2) return (float)logarithmicInterpolation(x2, y2, x1, y1, targetX);
  return (x1 > 0.0f) ? y1 * (targetX / x1) : y1;
}

static float freq_trace_guess(const float *xs, const float *ys, int count, float x) {
  if (count <= 0) return 0.0f;

  int idx[4];
  int n = 0;

  auto far_enough = [&](int cand) {
    for (int k = 0; k < n; ++k) {
      const float a = xs[cand], b = xs[idx[k]];
      const float ref = fmaxf(fabsf(a), fabsf(b));
      if (ref <= 0.0f || fabsf(a - b) < kGuessMinSpread * ref) return false;
    }
    return true;
  };

  auto pick = [&](int side) {
    int best = -1;
    for (int i = 0; i < count; ++i) {
      bool used = false;
      for (int k = 0; k < n; ++k) { if (idx[k] == i) used = true; }
      if (used) continue;
      if (side < 0 && xs[i] > x) continue;
      if (side > 0 && xs[i] < x) continue;
      if (!far_enough(i)) continue;
      if (best < 0 || fabsf(xs[i] - x) < fabsf(xs[best] - x)) best = i;
    }
    return best;
  };

  int cand = pick(-1); if (cand >= 0) idx[n++] = cand;
  cand = pick(+1);     if (cand >= 0) idx[n++] = cand;
  while (n < 4) {
    cand = pick(0);
    if (cand < 0) break;
    idx[n++] = cand;
  }
  if (n == 0) return 0.0f;

  // Order nearest-first
  for (int i = 1; i < n; ++i) {
    for (int j = i; j > 0 && fabsf(xs[idx[j]] - x) < fabsf(xs[idx[j - 1]] - x); --j) {
      int t = idx[j]; idx[j] = idx[j - 1]; idx[j - 1] = t;
    }
  }

  if (n >= 4) {
    float fit = lsq_quadratic(xs, ys, idx, n, x);
    if (!isnan(fit)) return fit;
    n = 3;
  }

  return extrapolate_amp_for_freq(n, xs[idx[0]], ys[idx[0]],
                                  (n > 1) ? xs[idx[1]] : 0.0f, (n > 1) ? ys[idx[1]] : 0.0f,
                                  (n > 2) ? xs[idx[2]] : 0.0f, (n > 2) ? ys[idx[2]] : 0.0f, x);
}

static float amp0_fit_freq(const float *amps, const float *freqs, int count) {
  int idx[kAmp0FitPoints];
  int n = 0;

  while (n < kAmp0FitPoints) {
    int best = -1;
    for (int i = 0; i < count; ++i) {
      if (!(amps[i] > 0.0f && freqs[i] > 0.0f)) continue;
      bool usable = true;
      for (int k = 0; k < n; ++k) {
        if (idx[k] == i || fabsf(amps[i] - amps[idx[k]]) < kGuessMinSpread * fmaxf(amps[i], amps[idx[k]])) {
          usable = false; break;
        }
      }
      if (usable && (best < 0 || amps[i] < amps[best])) best = i;
    }
    if (best < 0) break;
    idx[n++] = best;
  }
  if (n < 2) return 0.0f;

  double sumA = 0.0, sumF = 0.0, sumAA = 0.0, sumAF = 0.0;
  float lowestFreq = freqs[idx[0]];
  for (int k = 0; k < n; ++k) {
    double a = (double)amps[idx[k]];
    double f = (double)freqs[idx[k]];
    sumA += a; sumF += f; sumAA += a * a; sumAF += a * f;
    if (freqs[idx[k]] < lowestFreq) lowestFreq = freqs[idx[k]];
  }

  double det = (double)n * sumAA - sumA * sumA;
  if (det <= 0.0) return 0.0f;

  double slope     = ((double)n * sumAF - sumA * sumF) / det;
  double intercept = (sumF - slope * sumA) / (double)n;

  if (slope <= 0.0 || !(intercept > 0.0) || intercept >= (double)lowestFreq) return 0.0f;

  Serial.println((String)"[AMP0_FIT] DCO=" + currentDCO + " f0=" + fmt_freq((float)intercept) +
                 " Hz slope=" + (float)(1.0 / slope) + " cnt/Hz points=" + n);
  return (float)intercept;
}

static float freq_trace_local_slope(const float *freqs, const float *amps, int count, float freqRef) {
  if (freqRef <= 0.0f) return 1.0f;
  int i1 = -1, i2 = -1;
  for (int i = 0; i < count; ++i) {
    if (freqs[i] <= 0.0f || amps[i] <= 0.0f) continue;
    float d = fabsf(logf(freqs[i] / freqRef));
    if (i1 < 0 || d < fabsf(logf(freqs[i1] / freqRef))) { i2 = i1; i1 = i; }
    else if (i2 < 0 || d < fabsf(logf(freqs[i2] / freqRef))) { i2 = i; }
  }
  if (i1 < 0 || i2 < 0 || amps[i1] == amps[i2] || freqs[i1] == freqs[i2]) return 1.0f;

  float s = logf(freqs[i2] / freqs[i1]) / logf(amps[i2] / amps[i1]);
  if (!(s > 0.5f)) return 0.5f;
  if (s > 2.0f)    return 2.0f;
  return s;
}

static float freq_trace_power_seed(const float *freqs, const float *amps, int count, float ampTarget) {
  if (ampTarget <= 0.0f) return 0.0f;
  int top = -1;
  for (int i = 0; i < count; ++i) {
    if (freqs[i] <= 0.0f || amps[i] <= 0.0f) continue;
    if (top < 0 || amps[i] > amps[top]) top = i;
  }
  if (top < 0) return 0.0f;
  float s = freq_trace_local_slope(freqs, amps, count, freqs[top]);
  return freqs[top] * powf(ampTarget / amps[top], s);
}

// =============================================================================
// Low-Level Search and Probing Primitives
// =============================================================================

double compute_gap_tolerance_for_freq(double freqHz, double dutyErrorFraction) {
  if (freqHz <= 0.0) return 1e6;
  return 2.0 * dutyErrorFraction * (1e6 / freqHz);
}

static inline float calibration_interval_ratio() {
  return powf(2.0f, (float)calibration_note_interval / 12.0f);
}

static float freq_move_cents(float fromHz, float toHz) {
  if (fromHz <= 0.0f || toHz <= 0.0f) return 1e9f;
  return fabsf(1200.0f * log2f(toHz / fromHz));
}

static void wait_periods(float freqHz, float periods, uint32_t minUs) {
  uint32_t us = minUs;
  if (freqHz > 0.0f) {
    uint32_t p = (uint32_t)(periods * 1000000.0f / freqHz + 0.999f);
    if (p > us) us = p;
  }
  if (us >= 1000u) delay(us / 1000u);
  uint32_t rem = us % 1000u;
  if (rem) delayMicroseconds(rem);
}

static void drive_freq(float freqHz, uint16_t amp) {
  calibrationFreqHz     = freqHz;
  ampCompCalibrationVal = amp;

  // EXPLICITLY PROGRAM THE RANGE PWM SLICE HARDWARE
  write_range_pwm(currentDCO, amp);
  autotune_drive_core(currentDCO, freqHz, amp);
  g_lastDrivenFreqHz    = freqHz;
}

static float search_step_cap_cents(float freqHz) {
  if (freqHz >= kSearchStepHighHz)    return kSearchStepCentsHigh;
  if (freqHz >= kSearchStepLowHz)     return kSearchStepCentsMid;
  if (freqHz >= kSearchStepVeryLowHz) return kSearchStepCentsLow;
  return kSearchStepCentsVeryLow;
}

static double snap_min_freq_step(double from, double to) {
  if (fabs(to - from) >= (double)kMinFreqStepHz) return to;
  return (to >= from) ? (from + (double)kMinFreqStepHz) : (from - (double)kMinFreqStepHz);
}

static double next_probe_in_bracket(double fLo, double fHi, double gLo, double gHi, bool edgeFromTimeout, double noiseGapUs) {
  double lLo = log(fLo);
  double lHi = log(fHi);

  bool interpolate = (autotuneSearchMode != SEARCH_BISECT) && !edgeFromTimeout && gLo < 0.0 && gHi > 0.0;
  if (interpolate && autotuneSearchMode == SEARCH_GATED) {
    interpolate = (-gLo > noiseGapUs) && (gHi > noiseGapUs);
  }

  double next = 0.0;
  if (interpolate) {
    next = exp(lLo + (lHi - lLo) * (gLo / (gLo - gHi)));
    double guardLo = exp(lLo + (lHi - lLo) * 0.05);
    double guardHi = exp(lHi - (lHi - lLo) * 0.05);
    if (!(next > guardLo && next < guardHi)) next = 0.0;
  }
  return (next > 0.0) ? next : sqrt(fLo * fHi);
}

float measure_duty_at_freq(float freqHz, uint16_t amp, bool hiRes) {
  const CalPrecisionProfile &prec = cal_precision();
  float movedCents = freq_move_cents(g_lastDrivenFreqHz, freqHz);
  bool  bigMove    = (movedCents >= kSettleBigMoveCents);

  gapGateFreqHz = freqHz;
  drive_freq(freqHz, amp);
  wait_periods(freqHz, prec.settlePeriods, prec.settleMinMs * 1000u);

  uint8_t mode = hiRes ? 3 : 0;
  ++g_lastFreqBisectProbes;
  ++calRunProbes;

  GapMeasurement gm = measure_gap(mode);
  if (gm.timedOut && bigMove) {
    ++g_lastFreqBisectProbes;
    ++g_lastSettleChecks;
    ++calRunProbes;
    gm = measure_gap(mode);
  }
  if (gm.timedOut) {
    if (autotuneDebug >= 2) {
      Serial.println((String)"  [FREQ_PROBE] DCO=" + currentDCO + " Freq=" + fmt_freq(freqHz) + "Hz" +
      " TargetAMP=" + amp + " (HW RangeCC=" + range_level_readback(currentDCO) +
      " PW_CC=" + pw_level_readback(cal_pw_channel(currentDCO)) + ") -> TIMEOUT");
    }
    gapGateFreqHz = 0.0f;
    return kGapTimeoutSentinel;
  }

  int checks = (movedCents >= kSettleSkipCents) ? (bigMove ? (int)prec.settleMaxChecks : 1) : 0;
  if (amp == 0 && checks < 3) checks = 3;

  double stableTol = compute_gap_tolerance_for_freq(freqHz, prec.bisectDutyTol);
  if (stableTol < prec.bisectGapFloorUs) stableTol = prec.bisectGapFloorUs;
  stableTol *= (double)prec.settleStableMult;

  float value   = gm.value;
  bool  settled = (checks == 0);
  g_lastDutyUnsettled = false;

  for (int c = 0; c < checks; ++c) {
    if (calibrationCancelRequested) break;
    ++g_lastFreqBisectProbes;
    ++g_lastSettleChecks;
    ++calRunProbes;
    GapMeasurement again = measure_gap(mode);
    if (again.timedOut) continue;

    if (fabsf(again.value - value) <= (float)stableTol) {
      value   = 0.5f * (value + again.value);
      settled = true;
      break;
    }
    if (amp == 0) {
      if (fabsf(again.value) < fabsf(value)) value = again.value;
    } else {
      value = again.value;
    }
  }

  if (!settled && amp == 0) g_lastDutyUnsettled = true;
  gapGateFreqHz = 0.0f;

  float result = -(value - duty_trim_gap_us(currentDCO, freqHz));
  
  if (osc_has_inverted_amp_duty(currentDCO)) {
    result = -result;
  }

  if (autotuneDebug >= 2) {
    Serial.println((String)"  [FREQ_PROBE] DCO=" + currentDCO + " Freq=" + fmt_freq(freqHz) + "Hz" +
    " TargetAMP=" + amp + " (HW RangeCC=" + range_level_readback(currentDCO) +
    " PW_CC=" + pw_level_readback(cal_pw_channel(currentDCO)) + ")" +
    " -> GapUs=" + result + " DutyErr=" + String(duty_err_pct_from_gap(result, freqHz), 3) + "%");
  }
  return result;
}

float find_freq_for_duty50(uint16_t amp, float freqGuess, float windowRatio, bool refine, const FreqSearchBounds *bounds) {
  if (windowRatio < 1.05f) windowRatio = 1.05f;
  if (freqGuess <= 0.0f)   return 0.0f;

  double boundLo = (bounds != nullptr) ? (double)bounds->loHz : 0.0;
  double boundHi = (bounds != nullptr) ? (double)bounds->hiHz : 0.0;
  bool   bounded = (boundLo > 0.0 && boundHi > boundLo);

  if (bounded) {
    if (freqGuess < (float)boundLo) freqGuess = (float)boundLo;
    if (freqGuess > (float)boundHi) freqGuess = (float)boundHi;
  }

  ampCompCalibrationVal  = amp;
  g_lastFreqBisectGapUs  = kGapTimeoutSentinel;
  g_lastFreqBisectProbes = 0;
  g_lastSettleChecks     = 0;

  const CalPrecisionProfile &prec = cal_precision();
  int   maxProbes   = refine ? prec.bisectIters : 24;
  float windowCents = 1200.0f * log2f(windowRatio);
  int   windows     = refine ? prec.bisectWindows : 2;
  float travelBudget = windowCents * (float)(windows + 1);

  float bestFreq = 0.0f, bestAbsGap = 1e9f, bestSignedGap = 0.0f;
  double fLo = 0.0, fHi = 0.0, gLo = 0.0, gHi = 0.0;
  bool hiFromTimeout = false, loFromTimeout = false;
  int lastSide = 0, timeouts = 0;

  double f = (double)freqGuess;
  float stepCents = fminf(search_step_cap_cents(freqGuess), 0.25f * windowCents);
  float travelled = 0.0f;
  double lowGoodFreq = 0.0, highGoodFreq = 0.0;
  double tol = prec.bisectGapFloorUs;

  for (int probe = 0; probe < maxProbes; ++probe) {
    if (calibrationCancelRequested) return bestFreq;

    float diff     = measure_duty_at_freq((float)f, amp, refine);
    bool  timedOut = (diff == kGapTimeoutSentinel);
    bool  signOnly = timedOut || (amp == 0 && g_lastDutyUnsettled);

    if (!timedOut) {
      if (f > highGoodFreq) highGoodFreq = f;
      if (lowGoodFreq == 0.0 || f < lowGoodFreq) lowGoodFreq = f;
      if (fabsf(diff) < bestAbsGap) {
        bestAbsGap    = fabsf(diff);
        bestSignedGap = diff;
        bestFreq      = (float)f;
      }
      tol = compute_gap_tolerance_for_freq(f, prec.bisectDutyTol);
      if (tol < prec.bisectGapFloorUs) tol = prec.bisectGapFloorUs;
      if (fabsf(diff) <= tol) break;
    }

    int side = 0;
    if (!timedOut) {
      side = (diff > 0.0f) ? +1 : -1;
      timeouts = 0;
    } else {
      ++timeouts;
      if (lowGoodFreq > 0.0 && f < lowGoodFreq) side = -1;
      else side = +1;
    }

    if (side > 0) { fHi = f; gHi = timedOut ? 0.0 : (double)diff; hiFromTimeout = signOnly; }
    else          { fLo = f; gLo = timedOut ? 0.0 : (double)diff; loFromTimeout = signOnly; }

    if (side == lastSide) {
      if (side > 0) gLo *= 0.5;
      else          gHi *= 0.5;
    }
    lastSide = side;

    if (!bounded && timeouts >= kMaxSearchTimeouts) break;

    if (fLo > 0.0 && fHi > 0.0) {
      double widthHz    = fHi - fLo;
      double widthCents = 1200.0 * log2(fHi / fLo);
      if (widthHz < (double)kMinFreqStepHz || (widthCents < 3.0 && bestAbsGap <= tol)) break;

      double prevF = f;
      f = next_probe_in_bracket(fLo, fHi, gLo, gHi, hiFromTimeout || loFromTimeout, tol * (double)prec.settleStableMult);
      f = snap_min_freq_step(prevF, f);
      if (f <= fLo) f = fLo + (double)kMinFreqStepHz;
      if (f >= fHi) f = fHi - (double)kMinFreqStepHz;
      if (f <= fLo || f >= fHi) break;
      continue;
    }

    if (travelled >= travelBudget) break;

    if (!timedOut) {
      float propCents = fabsf(duty_err_pct_from_gap(diff, (float)f)) * (100.0f / kSearchSlopeMinPctPer100Cents);
      stepCents = fminf(stepCents, fmaxf(propCents, kSearchStepFloorCents));
    }

    double prev = f;
    f = f * pow(2.0, (side > 0 ? -1.0 : 1.0) * (double)stepCents / 1200.0);
    f = snap_min_freq_step(prev, f);

    if (bounded) {
      if (f < boundLo) f = boundLo;
      if (f > boundHi) f = boundHi;
      if (f == prev) break;
    }
    travelled += stepCents;

    bool nothingMeasuredYet = (highGoodFreq == 0.0);
    stepCents = fminf(stepCents * 1.6f, (bounded && nothingMeasuredYet) ? kHuntStepMaxCents : search_step_cap_cents((float)f));
    if (timedOut && !nothingMeasuredYet) stepCents *= 0.5f;
  }

  if (bestAbsGap >= 1e9f) return 0.0f;
  if (!refine) {
    g_lastFreqBisectGapUs = bestSignedGap;
    return bestFreq;
  }

  // Refinement Confirm
  int confirmReads  = (prec.confirmReads  < 1) ? 1 : prec.confirmReads;
  int confirmRounds = (prec.confirmRounds < 1) ? 1 : prec.confirmRounds;
  float bestConfirmedFreq = 0.0f, bestConfirmedGap = 1e9f, bestConfirmedSign = 0.0f;
  f = (double)bestFreq;

  for (int round = 0; round < confirmRounds; ++round) {
    if (calibrationCancelRequested) break;
    float sum = 0.0f;
    int   n   = 0;
    for (int read = 0; read < confirmReads; ++read) {
      float d = measure_duty_at_freq((float)f, amp, true);
      if (d == kGapTimeoutSentinel) { n = 0; break; }
      sum += d;
      ++n;
    }
    if (n == 0) break;

    float avg = sum / (float)n;
    if (fabsf(avg) < bestConfirmedGap) {
      bestConfirmedGap  = fabsf(avg);
      bestConfirmedSign = avg;
      bestConfirmedFreq = (float)f;
    }

    double acceptFrac = (amp == 0) ? ((double)kEndpointAcceptDutyPct / 100.0) : prec.bisectDutyTol;
    double roundTol = compute_gap_tolerance_for_freq(f, acceptFrac);
    if (roundTol < prec.bisectGapFloorUs) roundTol = prec.bisectGapFloorUs;
    if (fabsf(avg) <= roundTol) break;

    if (avg > 0.0f) { fHi = f; gHi = (double)avg; hiFromTimeout = false; }
    else            { fLo = f; gLo = (double)avg; }
    if (!(fLo > 0.0 && fHi > 0.0)) break;

    double next = next_probe_in_bracket(fLo, fHi, gLo, gHi, hiFromTimeout, roundTol * (double)prec.settleStableMult);
    if (!(next > 0.0)) break;
    f = snap_min_freq_step(f, next);
  }

  if (bestConfirmedGap >= 1e9f) {
    g_lastFreqBisectGapUs = bestSignedGap;
    return bestFreq;
  }

  float searchDuty  = fabsf(duty_err_pct_from_gap(bestAbsGap, bestFreq));
  float confirmDuty = fabsf(duty_err_pct_from_gap(bestConfirmedGap, bestConfirmedFreq));
  float acceptPct   = (amp == 0) ? kEndpointAcceptDutyPct : (float)(prec.bisectDutyTol * 100.0);

  if (searchDuty <= acceptPct && confirmDuty > acceptPct) {
    g_lastFreqBisectGapUs = bestSignedGap;
    return bestFreq;
  }

  g_lastFreqBisectGapUs = bestConfirmedSign;
  return bestConfirmedFreq;
}

// =============================================================================
// Endpoint & Scan Helpers
// =============================================================================

static FreqSearchBounds amp0_search_band(float firstPairHz) {
  float hi = firstPairHz * 0.99f;
  float lo = firstPairHz / kAmp0BandRatio;
  if (lo < kAmp0MinFreqHz) lo = kAmp0MinFreqHz;
  if (!(lo < hi)) lo = hi / 1.05f;
  return { lo, hi };
}

static float scan_duty_at_freq(float freqHz, uint16_t amp) {
  ampCompCalibrationVal = amp;
  gapGateFreqHz = freqHz;

  drive_freq(freqHz, amp);

  uint32_t settleMs = kAmp0ScanSettleMs;
  if (freqHz > 0.0f) {
    uint32_t onePeriodMs = (uint32_t)(1000.0f / freqHz) + 1;
    if (onePeriodMs > settleMs) settleMs = onePeriodMs;
  }
  delay(settleMs);
  ++calRunProbes;

  GapMeasurement gm = measure_gap(3);
  gapGateFreqHz = 0.0f;
  if (gm.timedOut) return kGapTimeoutSentinel;
  
  float result = -(gm.value - duty_trim_gap_us(currentDCO, freqHz));
  
  if (osc_has_inverted_amp_duty(currentDCO)) {
    result = -result;
  }
  
  return result;
}

static FreqSearchBounds amp0_prescan(FreqSearchBounds band, float fallbackHz, float *seedOut) {
  *seedOut = fallbackHz;
  g_lastAmp0ScanSeedHz = 0.0f;
  if (!(band.loHz > 0.0f && band.hiHz > band.loHz) || kAmp0ScanPoints < 2) return band;

  double ratio = pow((double)band.loHz / (double)band.hiHz, 1.0 / (double)(kAmp0ScanPoints - 1));
  float bestFreq = 0.0f, bestGap = 0.0f;
  bool found = false;
  float aboveFreq = 0.0f, aboveGap = 0.0f, belowFreq = 0.0f, belowGap = 0.0f;
  double f = (double)band.hiHz;

  for (int i = 0; i < kAmp0ScanPoints; ++i, f *= ratio) {
    if (calibrationCancelRequested) break;
    float gap = scan_duty_at_freq((float)f, 0);
    if (gap == kGapTimeoutSentinel) continue;

    if (!found || fabsf(gap) < fabsf(bestGap)) {
      bestFreq = (float)f;
      bestGap  = gap;
      found    = true;
    }
    if (gap > 0.0f) {
      aboveFreq = (float)f; aboveGap = gap;
      continue;
    }
    belowFreq = (float)f; belowGap = gap;
    break;
  }

  if (belowFreq > 0.0f && aboveFreq > belowFreq && aboveGap > belowGap) {
    double t = (double)(-belowGap) / (double)(aboveGap - belowGap);
    *seedOut = (float)((double)belowFreq * pow((double)aboveFreq / (double)belowFreq, t));
    g_lastAmp0ScanSeedHz = *seedOut;
    return { belowFreq, aboveFreq };
  }

  if (found) *seedOut = bestFreq;
  return band;
}

float measure_lowest_freq_at_amp0(float freqSeedHz, const FreqSearchBounds *bounds) {
  if (freqSeedHz <= 0.0f) return 0.0f;
  if (bounds == nullptr) {
    return find_freq_for_duty50(0, freqSeedHz, kBottomEndpointWindowRatio, true);
  }
  float seedHz = freqSeedHz;
  FreqSearchBounds bracket = amp0_prescan(*bounds, freqSeedHz, &seedHz);
  return find_freq_for_duty50(0, seedHz, kBottomEndpointWindowRatio, true, &bracket);
}

void apply_measured_lowest_freq(DCOCalibrationContext& ctx) {
  float prevHz = (float)ctx.calibrationData[0] / 100.0f;
  if (ctx.calibrationData[2] == 0) return;

  float firstPairHz = (float)ctx.calibrationData[2] / 100.0f;
  FreqSearchBounds bounds = amp0_search_band(firstPairHz);

  float seedHz = prevHz;
  if (!(seedHz >= bounds.loHz && seedHz <= bounds.hiHz)) {
    seedHz = (seedHz < bounds.loHz) ? bounds.loHz : bounds.hiHz;
  }

  float foundHz = measure_lowest_freq_at_amp0(seedHz, &bounds);
  if (foundHz <= 0.0f) return;

  float foundErr = duty_err_pct_from_gap(g_lastFreqBisectGapUs, foundHz);
  if (!(foundHz >= bounds.loHz && foundHz <= bounds.hiHz) || fabsf(foundErr) > kEndpointAcceptDutyPct) {
    return;
  }

  ctx.calibrationData[0] = (uint32_t)(foundHz * 100.0f);
  ctx.calibrationData[1] = 0;
  cal_report_set_pair_from_gap(0, g_lastFreqBisectGapUs, foundHz, CAL_SRC_ENDPOINT_AMP0);
}

float find_highest_freq(DCOCalibrationContext& ctx, int pairsFilled) {
  CalPrecisionOverride fineForEndpoint(
    (calibrationPrecision == CAL_PRECISION_FAST) ? calibrationPrecision : CAL_PRECISION_FINE);

  float knownFreq[kCalReportPairs];
  float knownAmp[kCalReportPairs];
  int knownCount = 0;
  if (pairsFilled > kCalReportPairs) pairsFilled = kCalReportPairs;

  for (int p = 1; p < pairsFilled; ++p) {
    float f = (float)ctx.calibrationData[2 * p] / 100.0f;
    float a = (float)ctx.calibrationData[2 * p + 1];
    if (f <= 0.0f || f >= 100000.0f || a <= 0.0f) continue;
    knownFreq[knownCount] = f;
    knownAmp[knownCount]  = a;
    ++knownCount;
  }

  float fSeed = freq_trace_power_seed(knownFreq, knownAmp, knownCount, (float)DIV_COUNTER);
  float windowRatio = kTopEndpointWindowRatio;
  if (fSeed <= 0.0f) {
    fSeed = note_to_freq(DCO_calibration_current_note);
    windowRatio = calibration_interval_ratio();
  }

  float bestFreq = find_freq_for_duty50(DIV_COUNTER, fSeed, windowRatio, true);
  float lastFreq = (knownCount > 0) ? knownFreq[knownCount - 1] : 0.0f;

  if (bestFreq <= lastFreq && knownCount > 0 && !calibrationCancelRequested) {
    float fRetry = lastFreq * calibration_interval_ratio();
    bestFreq = find_freq_for_duty50(DIV_COUNTER, fRetry, calibration_interval_ratio(), true);
  }
  if (bestFreq <= 0.0f) {
    bestFreq = (lastFreq > 0.0f) ? lastFreq * calibration_interval_ratio() : note_to_freq(DCO_calibration_current_note);
  }

  return bestFreq * 100.0f;
}

float find_lowest_freq() {
  ampCompCalibrationVal = 0;
  if (chanLevelVoiceDataSize < 8) return 0.0f;

  float fitAmps[kAmp0FitPoints + 3];
  float fitFreqs[kAmp0FitPoints + 3];
  int fitCount = 0;

  for (int j = 2; j + 1 < chanLevelVoiceDataSize && fitCount < (int)(sizeof(fitAmps) / sizeof(fitAmps[0])); j += 2) {
    float fHz = (float)calibrationData[j] / 100.0f;
    float amp = (float)calibrationData[j + 1];
    if (!(fHz > 0.0f) || !(amp > 0.0f)) continue;
    fitAmps[fitCount]  = amp;
    fitFreqs[fitCount] = fHz;
    ++fitCount;
  }

  float fitHz = amp0_fit_freq(fitAmps, fitFreqs, fitCount);
  if (fitHz > 0.0f) return fitHz * 100.0f;

  float f0 = (float)calibrationData[2], p0 = (float)calibrationData[3];
  float f1 = (float)calibrationData[4], p1 = (float)calibrationData[5];
  float f2 = (float)calibrationData[6], p2 = (float)calibrationData[7];

  if (p0 == p1 || p1 == p2 || p0 == p2) {
    return linearInterpolation(p0, f0, p1, f1, 0.0f);
  }

  float est = quadraticInterpolation(p0, f0, p1, f1, p2, f2, 0.0f);
  return (est < 0.0f) ? 0.0f : est;
}

// =============================================================================
// Calibration Routine A: Classic Step Search
// =============================================================================

static float measure_gap_for_amp(uint16_t ampPwm) {
  const float freqHz = note_to_freq(DCO_calibration_current_note);
  ampCompCalibrationVal = ampPwm;

  // EXPLICITLY PROGRAM THE RANGE PWM SLICE HARDWARE
  write_range_pwm(currentDCO, ampPwm);
  autotune_drive_core(currentDCO, note_to_freq(DCO_calibration_current_note), ampPwm);
  settle_for_freq((double)freqHz);
  ++calRunProbes;

  GapMeasurement gm = measure_gap(0);

  if (gm.timedOut) {
    if (autotuneDebug >= 2) {
      Serial.println((String)"  [AMP_PROBE] DCO=" + currentDCO + " TargetAMP=" + ampPwm +
      " (HW RangeCC=" + range_level_readback(currentDCO) + ") -> TIMEOUT");
    }
    return kGapTimeoutSentinel;
  }

  float result = -(gm.value - duty_trim_gap_us(currentDCO, freqHz));
  
  if (osc_has_inverted_amp_duty(currentDCO)) {
    result = -result;
  }

  if (autotuneDebug >= 2) {
    double dutyErrPct = duty_err_pct_from_gap(result, freqHz);
    Serial.println((String)"  [AMP_PROBE] DCO=" + currentDCO + " TargetAMP=" + ampPwm +
    " (HW RangeCC=" + range_level_readback(currentDCO) + ")" +
    " -> GapUs=" + result + " DutyErr=" + String(dutyErrPct, 3) + "%");
  }
  return result;
}

// Helper: compute initial amplitude (range PWM) guess with strict anti-runaway clamping
static uint16_t compute_initial_amp_for_note(
  const DCOCalibrationContext& ctx,
  int j
) {
  float guess = 0.0f;
  float prevAmp = (j >= 6) ? (float)ctx.calibrationData[j - 1] : (float)ctx.calibrationData[3];
  if (prevAmp < 1.0f) prevAmp = (float)ctx.initManualAmpByOsc[ctx.dcoIndex];

  if (j == 4) {
    guess = (float)(ctx.initManualAmpByOsc[ctx.dcoIndex] + ctx.manualOffsetByOsc[ctx.dcoIndex]) * 1.35f;
  } else if (j == 6) {
    guess = (float)logarithmicInterpolation(
      ctx.calibrationData[2],
      ctx.calibrationData[3],
      ctx.calibrationData[4],
      ctx.calibrationData[5],
      note_to_freq(ctx.currentNote) * 100.0f
    );
  } else {
    guess = quadraticInterpolation(
      (float)ctx.calibrationData[j - 6], (float)ctx.calibrationData[j - 5],
                                   (float)ctx.calibrationData[j - 4], (float)ctx.calibrationData[j - 3],
                                   (float)ctx.calibrationData[j - 2], (float)ctx.calibrationData[j - 1],
                                   note_to_freq(ctx.currentNote) * 100.0f
    );
  }

  // Anti-Runaway Clamp:
  // For a 5-semitone interval (~1.33x freq), amp comp should realistically grow by 1.1x to 1.6x.
  // If the polynomial dips negative, is NaN, or explodes higher than 1.8x, fall back to safe scaling.
  if (isnan(guess) || guess < prevAmp || guess > (prevAmp * 1.8f)) {
    guess = prevAmp * 1.33f;
  }

  if (guess < 1.0f) guess = 1.0f;
  if (guess > (float)DIV_COUNTER) guess = (float)DIV_COUNTER;

  return (uint16_t)lroundf(guess);
}

void calibrate_DCO(DCOCalibrationContext& ctx, double dutyErrorFraction) {
  const int rangeSamples = 2;
  const int numPresetVoltages = chanLevelVoiceDataSize;
  const int kMaxSearchIterations = 150;
  const unsigned long kMaxNoteSearchMs = 25000;
  const int kMaxConsecutiveTimeouts = 20;

  Serial.println((String)"\n=======================================================");
  Serial.println((String)"[DCO_CAL] Starting Classic Amp Calibration for DCO=" + ctx.dcoIndex);
  Serial.println("=======================================================");

  for (int j = 4; j < numPresetVoltages; j += 2) {
    if (calibrationCancelRequested) return;

    ctx.currentNote = DCO_calibration_start_note + (calibration_note_interval * (j - 4) / 2);
    VOICE_NOTES[0] = ctx.currentNote;

    uint16_t initialAmpGuess = compute_initial_amp_for_note(ctx, j);
    uint16_t currentAmpCompCalibrationVal = initialAmpGuess;

    const double freqHz = note_to_freq(ctx.currentNote);
    double tolerance = compute_gap_tolerance_for_freq(freqHz, dutyErrorFraction);
    const double periodUs = (freqHz > 0.0) ? (1000000.0 / freqHz) : 0.0;

    Serial.println((String)"\n--- [DCO=" + ctx.dcoIndex + " Note=" + ctx.currentNote +
    " (" + fmt_freq((float)freqHz) + " Hz)] Initial Guess AMP=" + currentAmpCompCalibrationVal + " ---");

    // Only abort if a real, verified note reached the top rail
    if (currentAmpCompCalibrationVal >= (uint16_t)(DIV_COUNTER * 0.98f)) {
      Serial.println((String)"[DCO_CAL] Reached physical PWM ceiling at Note=" + ctx.currentNote);
      float highestFreqFound = find_highest_freq(ctx, j / 2);
      float lowestFreqCalc   = find_lowest_freq();

      ctx.calibrationData[j]     = (uint32_t)highestFreqFound;
      ctx.calibrationData[j + 1] = DIV_COUNTER;
      cal_report_set_pair_from_gap(j / 2, g_lastFreqBisectGapUs, highestFreqFound / 100.0f, CAL_SRC_ENDPOINT_FULL);

      ctx.calibrationData[0] = (uint32_t)lowestFreqCalc;
      ctx.calibrationData[1] = 0;

      for (int i = j + 2; i < numPresetVoltages; i += 2) {
        ctx.calibrationData[i]     = 20000000;
        ctx.calibrationData[i + 1] = DIV_COUNTER;
        cal_report_set_pair(i / 2, kCalDutyErrUnknown, CAL_SRC_SENTINEL);
      }
      break;
    }

    // Dynamic wide search window
    uint16_t minAmpComp = (currentAmpCompCalibrationVal > 200) ? (currentAmpCompCalibrationVal - 200) : 1;
    uint16_t maxAmpComp = min((uint32_t)DIV_COUNTER, (uint32_t)(currentAmpCompCalibrationVal + 300));

    autotune_drive_core(currentDCO, freqHz, currentAmpCompCalibrationVal);
    delay(20);

    uint16_t bestAmpComp = currentAmpCompCalibrationVal;
    float closestToZero = 50000.0f, previousAvgValue = 0.0f;
    int flipCounter = 0, consecutiveTimeouts = 0;
    unsigned long noteSearchStartMs = millis();

    for (int iteration = 0;; ++iteration) {
      if (calibrationCancelRequested) break;
      if (iteration >= kMaxSearchIterations || (millis() - noteSearchStartMs) > kMaxNoteSearchMs) {
        Serial.println((String)"  [TIMEOUT_GUARD] Max iterations reached. Keeping best AMP=" + bestAmpComp);
        break;
      }

      float avgValue = measure_gap_for_amp(currentAmpCompCalibrationVal);

      if (avgValue == kGapTimeoutSentinel) {
        Serial.println((String)"  Iter " + iteration + ": AMP=" + currentAmpCompCalibrationVal + " -> TIMEOUT (No signal)");
        if (++consecutiveTimeouts >= kMaxConsecutiveTimeouts) {
          Serial.println((String)"  [ABORT_NOTE] " + consecutiveTimeouts + " timeouts in a row. Keeping AMP=" + bestAmpComp);
          break;
        }
        // Step faster when lost in timeout territory
        int step = (consecutiveTimeouts > 4) ? 8 : 3;
        if (currentAmpCompCalibrationVal + step <= maxAmpComp) {
          currentAmpCompCalibrationVal += step;
        } else {
          maxAmpComp = min((uint32_t)DIV_COUNTER, (uint32_t)(maxAmpComp + 200));
          currentAmpCompCalibrationVal += step;
        }
        continue;
      }
      consecutiveTimeouts = 0;

      double dutyErrPct = duty_err_pct_from_gap(avgValue, freqHz);
      Serial.println((String)"  Iter " + iteration + ": AMP=" + currentAmpCompCalibrationVal +
      " -> gapUs=" + avgValue + " dutyErr=" + String(dutyErrPct, 3) + "%");

      if (fabsf(avgValue) < fabsf(closestToZero)) {
        closestToZero = avgValue;
        bestAmpComp = currentAmpCompCalibrationVal;
      }

      // Check for zero-crossing bracket
      if ((previousAvgValue > 0.0f && avgValue < 0.0f) || (previousAvgValue < 0.0f && avgValue > 0.0f)) {
        Serial.println("  --> Sign change crossed! Probing local neighbours...");
        for (int i = 0; i < rangeSamples; i++) {
          uint16_t lowV  = (currentAmpCompCalibrationVal > i + 1) ? (currentAmpCompCalibrationVal - (i + 1)) : 1;
          uint16_t highV = min((uint32_t)DIV_COUNTER, (uint32_t)(currentAmpCompCalibrationVal + (i + 1)));
          float lowM  = measure_gap_for_amp(lowV);
          float highM = measure_gap_for_amp(highV);
          if (fabsf(lowM) < fabsf(closestToZero))  { closestToZero = lowM;  bestAmpComp = lowV; }
          if (fabsf(highM) < fabsf(closestToZero)) { closestToZero = highM; bestAmpComp = highV; }
        }
        if (fabsf(closestToZero) <= tolerance) {
          Serial.println((String)"  [LOCKED] Optimal AMP=" + bestAmpComp + " (gapUs=" + closestToZero + ")");
          break;
        }
        tolerance *= 1.2;
        if (++flipCounter >= 3 && fabsf(closestToZero) <= tolerance * 2) break;
        tolerance *= 1.5;
      }

      // Adaptive step size based on error magnitude
      int magnitude = (fabsf(avgValue) < tolerance * 15) ? 1 : ((fabsf(avgValue) < tolerance * 40) ? 2 : 4);
      int32_t nextAmp = (int32_t)currentAmpCompCalibrationVal + ((avgValue > 0) ? magnitude : -magnitude);

      // Auto-widen window if pushing against boundary without sign change
      if (nextAmp > (int32_t)maxAmpComp && maxAmpComp < DIV_COUNTER) {
        maxAmpComp = min((uint32_t)DIV_COUNTER, (uint32_t)(maxAmpComp + 250));
      }
      if (nextAmp < (int32_t)minAmpComp && minAmpComp > 1) {
        minAmpComp = (minAmpComp > 150) ? (minAmpComp - 150) : 1;
      }

      nextAmp = constrain(nextAmp, (int32_t)minAmpComp, (int32_t)maxAmpComp);

      if ((uint16_t)nextAmp == currentAmpCompCalibrationVal) {
        Serial.println((String)"  [HARD_BOUND] Reached limit AMP=" + currentAmpCompCalibrationVal);
        break;
      }

      currentAmpCompCalibrationVal = (uint16_t)nextAmp;
      previousAvgValue = avgValue;
    }

    ctx.calibrationData[j]     = note_to_freq(ctx.currentNote) * 100;
    ctx.calibrationData[j + 1] = bestAmpComp;
    cal_report_set_pair_from_gap(j / 2, (fabsf(closestToZero) < 40000.0f) ? closestToZero : kGapTimeoutSentinel,
                                 note_to_freq(ctx.currentNote), CAL_SRC_RUNG);

    Serial.println((String)"[NOTE_RESULT] Note=" + ctx.currentNote + " Stored AMP=" + bestAmpComp +
    " Achieved Error=" + String(duty_err_pct_from_gap(closestToZero, freqHz), 3) + "%\n");
  }
}

// =============================================================================
// Calibration Routine B: FREQ_TRACE Method
// =============================================================================

static bool cal_table_is_monotonic(const uint32_t *data, int numPairs, uint8_t dcoIndex, const char *tag) {
  bool ok = true;
  uint32_t prevFreq = data[0], prevAmp = data[1];
  for (int p = 1; p < numPairs; ++p) {
    uint32_t f = data[2 * p], a = data[2 * p + 1];
    if (f < prevFreq || a < prevAmp) {
      Serial.println((String)"[" + tag + "] DCO=" + dcoIndex + " non-monotonic at pair " + p +
                     " (freq " + prevFreq + "->" + f + ", amp " + prevAmp + "->" + a + ")");
      ok = false;
    }
    prevFreq = f; prevAmp = a;
  }
  return ok;
}

static String freq_trace_quality(float gapUs, float freqHz, int probes, int settleChecks) {
  return (String)" gapUs=" + gapUs + " dutyErr=" + duty_err_pct_from_gap(gapUs, freqHz) +
         "% probes=" + probes + " settle=" + settleChecks;
}

struct FreqTraceProbeInfo {
  float gapUs;
  int   probes;
  int   settleChecks;
};
/* ORIGINAL EXCELLENT WORKING FUNCTION, REPLACED WITH NEW ONE BELOW
bool calibrate_DCO_freq_trace(DCOCalibrationContext& ctx) {
  constexpr int numPairs  = (int)(chanLevelVoiceDataSize / 2);
  constexpr int firstRung = 1;
  constexpr int lastRung  = numPairs - 2;
  constexpr int nRungs    = lastRung - firstRung + 1;
  const float   r         = calibration_interval_ratio();

  constexpr int kMaxKnown = numPairs + 8;
  float knownFreq[kMaxKnown];
  float knownAmp[kMaxKnown];
  int   knownCount = 0;

  auto add_known = [&](float f, float a) {
    if (knownCount < kMaxKnown) {
      knownFreq[knownCount] = f; knownAmp[knownCount] = a; ++knownCount;
    }
  };

  float    freqByPair[numPairs];
  uint16_t ampByPair[numPairs];

  // --- 1. Anchor Diagnostic & Probe ---
  uint16_t anchorAmp = ampComp440[ctx.dcoIndex];
  uint8_t  pwCh      = cal_pw_channel(ctx.dcoIndex);

  Serial.println((String)"[FREQ_TRACE_INIT] DCO=" + ctx.dcoIndex +
  " Recalled anchorAmp=" + anchorAmp +
  " | PW Channel=" + pwCh + " (GP" + PW_PINS[pwCh] +
  ") PW_CENTER=" + PW_CENTER[pwCh] +
  " (Hardware Readback CC=" + pw_level_readback(pwCh) + ")");

  if (anchorAmp == 0) {
    Serial.println((String)"[FREQ_TRACE_GUARD] DCO=" + ctx.dcoIndex +
    " 440 Hz anchor is 0! Run manual step 2 first.");
    return false;
  }

  float anchorFreq = find_freq_for_duty50(
    anchorAmp, note_to_freq(manual_cal_reference_note),
                                          kAnchorAcquireWindowRatio, true);

  if (calibrationCancelRequested || anchorFreq <= 0.0f) {
    Serial.println((String)"[FREQ_TRACE_GUARD] DCO=" + ctx.dcoIndex +
    " No signal at manual anchor amp=" + anchorAmp +
    " PW_raw=" + pw_level_readback(pwCh) +
    " (center=" + PW_CENTER[pwCh] + "); aborting.");
    return false;
  }

  add_known(anchorFreq, (float)anchorAmp);
  float anchorGapUs = g_lastFreqBisectGapUs;
  Serial.println((String)"[FREQ_TRACE] DCO=" + ctx.dcoIndex +
  " Anchor acquired: AMP=" + anchorAmp + " Freq=" + fmt_freq(anchorFreq) + " Hz" +
  freq_trace_quality(anchorGapUs, anchorFreq, g_lastFreqBisectProbes, g_lastSettleChecks));

  // 2. Manual Trim Point Measurement
  // SURGICAL FIX: Extract manual baseline values so they can be explicitly bound to Pair 1
  uint16_t manualAmp;
  float manualFreq;
  float manualGapUs;
  {
    int32_t manualAmp32 = (int32_t)ctx.initManualAmpByOsc[ctx.dcoIndex] + (int32_t)ctx.manualOffsetByOsc[ctx.dcoIndex];
    if (manualAmp32 < 1) manualAmp32 = 1;
    if (manualAmp32 > (int32_t)DIV_COUNTER) manualAmp32 = (int32_t)DIV_COUNTER;
    manualAmp = (uint16_t)manualAmp32;

    float nominalHz = note_to_freq(manual_DCO_calibration_start_note);
    manualFreq = find_freq_for_duty50(manualAmp, nominalHz, kManualNoteWindowRatio, true);
    manualGapUs = g_lastFreqBisectGapUs;

    if (calibrationCancelRequested) return false;
    if (manualFreq > 0.0f) add_known(manualFreq, (float)manualAmp);
  }

  // 3. Anchor Refinement
  {
    float target440 = note_to_freq(manual_cal_reference_note);
    uint16_t storedAmp = anchorAmp;
    float cents = 1200.0f * log2f(anchorFreq / target440);
    int tries = cal_precision().anchorTries;

    for (int attempt = 0; attempt < tries && fabsf(anchorFreq - target440) > 0.1f; ++attempt) {
      if (calibrationCancelRequested) return false;
      float ampGuess = freq_trace_guess(knownFreq, knownAmp, knownCount, target440);
      int32_t ampNext = (int32_t)lroundf(ampGuess);
      if (ampNext < 1) ampNext = 1;
      if (ampNext > (int32_t)DIV_COUNTER) ampNext = (int32_t)DIV_COUNTER;
      if (ampNext == (int32_t)anchorAmp) ampNext += (anchorFreq < target440) ? 1 : -1;
      if (ampNext < 1 || ampNext > (int32_t)DIV_COUNTER) break;

      float found = find_freq_for_duty50((uint16_t)ampNext, target440, kAnchorWindowRatio, true);
      if (found <= 0.0f) break;
      add_known(found, (float)ampNext);

      float newCents = 1200.0f * log2f(found / target440);
      if (fabsf(newCents) < fabsf(cents)) {
        anchorAmp = (uint16_t)ampNext; anchorFreq = found; anchorGapUs = g_lastFreqBisectGapUs; cents = newCents;
      }
    }

    if (anchorAmp != storedAmp) {
      ampComp440[ctx.dcoIndex] = anchorAmp;
      update_FS_AmpComp440(ctx.dcoIndex, anchorAmp);
    }
  }

  // 4. Bootstrap Probes
  {
    int nBootstrap = (calibrationPrecision == CAL_PRECISION_FAST) ? 2 : 4;
    for (int b = 0; b < nBootstrap; ++b) {
      if (calibrationCancelRequested) return false;
      int32_t amp = lroundf((float)anchorAmp * exp2f((float)kBootstrapSemitones[b] / 12.0f));
      if (amp < 1) amp = 1;
      if (amp > (int32_t)DIV_COUNTER) amp = (int32_t)DIV_COUNTER;
      if (amp == (int32_t)anchorAmp) continue;

      float fSeed = freq_trace_guess(knownAmp, knownFreq, knownCount, (float)amp);
      if (fSeed <= 0.0f) fSeed = anchorFreq;
      float fFound = find_freq_for_duty50((uint16_t)amp, fSeed, r, true);
      if (fFound > 0.0f) add_known(fFound, (float)amp);
    }
  }

  // 5. Derive Ladder Geometry
  int ladderInterval = calibration_note_interval;
  int anchorPair     = firstRung + (nRungs - 1) / 2;
  {
    float fFloorHz = note_to_freq(manual_DCO_calibration_start_note);
    float fLowEst  = freq_trace_guess(knownAmp, knownFreq, knownCount, 1.0f);
    if (!(fLowEst > fFloorHz)) fLowEst = fFloorHz;

    float ampHigh  = (float)DIV_COUNTER * 0.98f;
    float fHighEst = freq_trace_guess(knownAmp, knownFreq, knownCount, ampHigh);

    if (fLowEst > 0.0f && fHighEst > fLowEst) {
      float spanSemi = 12.0f * log2f(fHighEst / fLowEst);
      int want = (int)ceilf(spanSemi / (float)(nRungs + 1));
      if (want < 3)  want = 3;
      if (want > 12) want = 12;
      ladderInterval = want;

      float frac = logf(anchorFreq / fLowEst) / logf(fHighEst / fLowEst);
      if (frac < 0.0f) frac = 0.0f;
      if (frac > 1.0f) frac = 1.0f;
      anchorPair = firstRung + (int)lroundf(frac * (float)(nRungs - 1));
      if (anchorPair < firstRung) anchorPair = firstRung;
      if (anchorPair > lastRung)  anchorPair = lastRung;
    }
  }

  const float ladderRatio = powf(2.0f, (float)ladderInterval / 12.0f);
  calReportLadderInterval = ladderInterval;
  calReportAnchorPair     = anchorPair;

  freqByPair[anchorPair] = anchorFreq;
  ampByPair[anchorPair]  = anchorAmp;
  cal_report_set_pair_from_gap(anchorPair, anchorGapUs, anchorFreq, CAL_SRC_ANCHOR);

  auto retry_rung = [&](int p, float fTarget, int32_t& ampFixed, float& found,
                        FreqTraceProbeInfo& info, int32_t ampMin, int32_t ampMax) {
    for (int retry = 0; retry < cal_precision().rungRetries; ++retry) {
      float cents = 1200.0f * log2f(found / fTarget);
      if (fabsf(cents) <= 25.0f || calibrationCancelRequested) return;
      float slope = freq_trace_local_slope(knownFreq, knownAmp, knownCount, fTarget);
      int32_t ampNext = (int32_t)lroundf((float)ampFixed * powf(fTarget / found, 1.0f / slope));
      if (ampNext == ampFixed) ampNext += (found < fTarget) ? 1 : -1;
      if (ampNext < ampMin || ampNext > ampMax) return;

      float again = find_freq_for_duty50((uint16_t)ampNext, fTarget, ladderRatio, true);
      if (again <= 0.0f) return;
      add_known(again, (float)ampNext);

      float againCents = 1200.0f * log2f(again / fTarget);
      if (fabsf(againCents) < fabsf(cents)) {
        ampFixed = ampNext; found = again;
        info.gapUs = g_lastFreqBisectGapUs; info.probes = g_lastFreqBisectProbes; info.settleChecks = g_lastSettleChecks;
      }
    }
  };

  // 6. Trace Upward
  int highestTraced = anchorPair;
  for (int p = anchorPair + 1; p <= lastRung; ++p) {
    if (calibrationCancelRequested) return false;
    float fTarget = anchorFreq * powf(ladderRatio, (float)(p - anchorPair));
    float ampGuess = freq_trace_guess(knownFreq, knownAmp, knownCount, fTarget);
    if (ampGuess >= (float)DIV_COUNTER * 0.98f) break;

    int32_t ampFixed = (int32_t)(ampGuess + 0.5f);
    if (ampFixed <= (int32_t)ampByPair[p - 1]) ampFixed = (int32_t)ampByPair[p - 1] + 1;
    if (ampFixed > (int32_t)DIV_COUNTER) break;

    float found = find_freq_for_duty50((uint16_t)ampFixed, fTarget, ladderRatio, true);
    if (found <= 0.0f) break;

    add_known(found, (float)ampFixed);
    FreqTraceProbeInfo info = { g_lastFreqBisectGapUs, g_lastFreqBisectProbes, g_lastSettleChecks };
    retry_rung(p, fTarget, ampFixed, found, info, (int32_t)ampByPair[p - 1] + 1, (int32_t)DIV_COUNTER);

    freqByPair[p] = found; ampByPair[p] = (uint16_t)ampFixed;
    cal_report_set_pair_from_gap(p, info.gapUs, found, CAL_SRC_RUNG);
    highestTraced = p;
  }

  // 7. Trace Downward
  int lowestTraced = anchorPair;
  // SURGICAL FIX: Trace down to 2 instead of 1, reserving Pair 1 for the manual baseline
  for (int p = anchorPair - 1; p >= 2; --p) {
    if (calibrationCancelRequested) return false;
    float fTarget = anchorFreq * powf(ladderRatio, (float)(p - anchorPair));
    float ampGuess = freq_trace_guess(knownFreq, knownAmp, knownCount, fTarget);
    int32_t ampFixed = (int32_t)(ampGuess + 0.5f);
    if (ampFixed >= (int32_t)ampByPair[p + 1]) ampFixed = (int32_t)ampByPair[p + 1] - 1;
    
    // SURGICAL FIX: Stop trace if the amplitude or frequency gets too close to the manual baseline
    if (ampFixed <= manualAmp) break;

    float fGuess = freq_trace_guess(knownAmp, knownFreq, knownCount, (float)ampFixed);
    if (fGuess <= 0.0f) fGuess = freqByPair[p + 1] * ((float)ampFixed / (float)ampByPair[p + 1]);

    float found = find_freq_for_duty50((uint16_t)ampFixed, fGuess, ladderRatio, true);
    
    // SURGICAL FIX: Guard against merging into manual baseline
    if (found <= manualFreq * 1.05f) break; 
    if (found <= 0.0f) break;

    add_known(found, (float)ampFixed);
    FreqTraceProbeInfo info = { g_lastFreqBisectGapUs, g_lastFreqBisectProbes, g_lastSettleChecks };
    retry_rung(p, fTarget, ampFixed, found, info, 1, (int32_t)ampByPair[p + 1] - 1);

    freqByPair[p] = found; ampByPair[p] = (uint16_t)ampFixed;
    cal_report_set_pair_from_gap(p, info.gapUs, found, CAL_SRC_RUNG);
    lowestTraced = p;
  }

  if (calibrationCancelRequested) return false;

  // SURGICAL FIX: Explicitly map Pair 1 to the manual trimpot baseline
  freqByPair[1] = manualFreq;
  ampByPair[1]  = manualAmp;
  cal_report_set_pair_from_gap(1, manualGapUs, manualFreq, CAL_SRC_MANUAL);

  // 8. Full-Amp Endpoint
  int topPair = (highestTraced < lastRung) ? (highestTraced + 1) : (numPairs - 1);
  {
    CalPrecisionOverride fineForEndpoint(
      (calibrationPrecision == CAL_PRECISION_FAST) ? calibrationPrecision : CAL_PRECISION_FINE);

    float fPower = freq_trace_power_seed(knownFreq, knownAmp, knownCount, (float)DIV_COUNTER);
    float fQuad  = freq_trace_guess(knownAmp, knownFreq, knownCount, (float)DIV_COUNTER);
    float fSeed  = (fPower > 0.0f) ? fPower : fQuad;
    if (fPower > 0.0f && fQuad > 0.0f && fabsf(1200.0f * log2f(fQuad / fPower)) > 50.0f) {
      fSeed = fminf(fPower, fQuad);
    }
    if (fSeed <= freqByPair[highestTraced]) fSeed = freqByPair[highestTraced] * ladderRatio;

    float endFreq = find_freq_for_duty50(DIV_COUNTER, fSeed, kTopEndpointWindowRatio, true);
    if (!(endFreq > freqByPair[highestTraced]) && !calibrationCancelRequested) {
      endFreq = find_freq_for_duty50(DIV_COUNTER, freqByPair[highestTraced] * ladderRatio, kBottomEndpointWindowRatio, true);
    }

    if (endFreq > freqByPair[highestTraced]) {
      add_known(endFreq, (float)DIV_COUNTER);
      cal_report_set_pair_from_gap(topPair, g_lastFreqBisectGapUs, endFreq, CAL_SRC_ENDPOINT_FULL);
    } else {
      endFreq = fSeed;
      cal_report_set_pair(topPair, kCalDutyErrUnknown, CAL_SRC_FILLED);
    }
    freqByPair[topPair] = endFreq; ampByPair[topPair] = DIV_COUNTER;
  }

  for (int q = topPair + 1; q < numPairs; ++q) {
    freqByPair[q] = 200000.0f; ampByPair[q] = DIV_COUNTER;
    cal_report_set_pair(q, kCalDutyErrUnknown, CAL_SRC_SENTINEL);
  }

// 9. Amp-0 Bottom Endpoint
  // Base the Amp-0 boundary on Pair 1 (the manual baseline) 
  // so Pair 0 is mathematically forced to be lower than it.
  FreqSearchBounds f0Bounds = amp0_search_band(freqByPair[1]);
  float f0Model = amp0_fit_freq(knownAmp, knownFreq, knownCount);
  if (!(f0Model > 0.0f)) f0Model = freq_trace_guess(knownAmp, knownFreq, knownCount, 0.0f);

  float f0Est = f0Model;
  bool  amp0Calc = (autotuneAmp0Mode == AMP0_MODE_CALC) || (calibrationPrecision == CAL_PRECISION_FAST);

  if (amp0Calc) {
    if (!(f0Est > 0.0f)) f0Est = sqrtf(f0Bounds.loHz * f0Bounds.hiHz);
    if (f0Est < kAmp0StoreFloorHz) f0Est = kAmp0StoreFloorHz;
    if (f0Est > f0Bounds.hiHz)     f0Est = f0Bounds.hiHz;
    cal_report_set_pair(0, kCalDutyErrUnknown, CAL_SRC_FILLED);
  } else {
    if (!(f0Est > 0.0f)) f0Est = sqrtf(f0Bounds.loHz * f0Bounds.hiHz);
    if (f0Est < f0Bounds.loHz) f0Est = f0Bounds.loHz;
    if (f0Est > f0Bounds.hiHz) f0Est = f0Bounds.hiHz;

    float found = measure_lowest_freq_at_amp0(f0Est, &f0Bounds);
    float foundErr = duty_err_pct_from_gap(g_lastFreqBisectGapUs, found);
    if (found >= f0Bounds.loHz && found <= f0Bounds.hiHz && fabsf(foundErr) <= kEndpointAcceptDutyPct) {
      cal_report_set_pair_from_gap(0, g_lastFreqBisectGapUs, found, CAL_SRC_ENDPOINT_AMP0);
      f0Est = found;
    } else {
      float stored = (g_lastAmp0ScanSeedHz > 0.0f) ? g_lastAmp0ScanSeedHz : f0Model;
      if (!(stored > 0.0f)) stored = f0Est;
      if (stored < kAmp0StoreFloorHz) stored = kAmp0StoreFloorHz;
      if (stored > f0Bounds.hiHz)     stored = f0Bounds.hiHz;
      f0Est = stored;
      cal_report_set_pair(0, kCalDutyErrUnknown, CAL_SRC_FILLED);
    }
  }

  // SURGICAL FIX: Linear Fill Below Lowest Traced Rung down to Pair 2 (bridging lowestTraced to Pair 1)
  if (lowestTraced > 2) {
    float logF1 = logf(freqByPair[1]);
    float logFL = logf(freqByPair[lowestTraced]);
    float amp1  = (float)ampByPair[1];
    float ampL  = (float)ampByPair[lowestTraced];
    
    for (int q = lowestTraced - 1; q >= 2; --q) {
      float frac = (float)(q - 1) / (float)(lowestTraced - 1);
      freqByPair[q] = expf(logF1 + frac * (logFL - logF1));
      ampByPair[q]  = (uint16_t)(amp1 + frac * (ampL - amp1) + 0.5f);
      cal_report_set_pair(q, kCalDutyErrUnknown, CAL_SRC_FILLED);
    }
  }

  // 10. Commit to Buffer & Sanity Check
  ctx.calibrationData[0] = (uint32_t)(f0Est * 100.0f);
  ctx.calibrationData[1] = 0;
  for (int p = 1; p < numPairs; ++p) {
    ctx.calibrationData[2 * p]     = (uint32_t)(freqByPair[p] * 100.0f);
    ctx.calibrationData[2 * p + 1] = ampByPair[p];
  }

  return cal_table_is_monotonic(ctx.calibrationData, numPairs, ctx.dcoIndex, "FREQ_TRACE_ERROR");
}*/

// Re-anchor stops when |f-440| is within this (Hz).
static constexpr float kAnchorToleranceHz = 0.1f;

// Trace the freq(amp comp) curve by fixing a geometric amp-comp grid and
// measuring frequency at duty = 50% on each rung (amp → freq). Pair 0 is amp
// comp 0; pairs 1..(numPairs-1) are the measured grid with the **last pair**
// at DIV_COUNTER (real measured freq — no fake 200 kHz sentinel). No
// find_highest_freq; never DIV_COUNTER+1. Returns false when the emitted table
// fails monotonicity.
bool calibrate_DCO_freq_trace(DCOCalibrationContext& ctx) {
  constexpr int numPairs   = (int)(chanLevelVoiceDataSize / 2);
  constexpr int firstRung  = 1;              // pair 0 = amp-comp-0 endpoint
  constexpr int lastRung   = numPairs - 1;   // last table pair = measured DIV_COUNTER
  constexpr int nRungs     = lastRung - firstRung + 1;  // 21 with 22-pair tables
  static_assert(nRungs >= 4, "table needs room for a geometric amp grid");

  // Unmistakable on serial: if this line is missing, the board is not running
  // the amp-geom builder (stale binary / old shared symlink).
  Serial.println((String)"[FREQ_TRACE] DCO=" + ctx.dcoIndex +
                 " builder=AMP_GEOM_GRID A_H=DIV_COUNTER(" + DIV_COUNTER +
                 ") pairs=" + numPairs +
                 " (no sentinel, no freq-ladder, never DIV_COUNTER+1)");
  calReportAmpGrid = true;
  calReportLadderInterval = 0;  // obsolete freq-ladder label — do not print

  // Every point measured in this run feeds freq_trace_guess() seeds.
  constexpr int kMaxKnown = numPairs + 8;
  float knownFreq[kMaxKnown];
  float knownAmp[kMaxKnown];
  int   knownCount = 0;
  auto add_known = [&](float f, float a) {
    if (knownCount < kMaxKnown) {
      knownFreq[knownCount] = f;
      knownAmp[knownCount]  = a;
      ++knownCount;
    }
  };

  float    freqByPair[numPairs];
  uint16_t ampByPair[numPairs];
  for (int p = 0; p < numPairs; ++p) {
    freqByPair[p] = 0.0f;
    ampByPair[p]  = 0;
  }

  // --- Anchor at the manual 440 Hz operating point --------------------------
  uint16_t anchorAmp = ampComp440[ctx.dcoIndex];
  if (anchorAmp == 0) {
    Serial.println((String)"[FREQ_TRACE_GUARD] DCO=" + ctx.dcoIndex +
                   " 440 Hz anchor not set - run manual calibration step 2" +
                   " (PARAM_AMP_COMP_440) and store it; aborting (previous table kept)");
    return false;
  }
  float anchorFreq = find_freq_for_duty50(
    anchorAmp, note_to_freq(manual_cal_reference_note),
    kAnchorAcquireWindowRatio, true);
  if (calibrationCancelRequested) {
    return false;
  }
  if (anchorFreq <= 0.0f) {
    const uint8_t anchorPwCh = cal_pw_channel(ctx.dcoIndex);
    Serial.println((String)"[FREQ_TRACE_GUARD] DCO=" + ctx.dcoIndex +
                   " no signal at manual anchor amp=" + anchorAmp +
                   " PW_raw=" + pw_level_readback(anchorPwCh) +
                   " (centre " + PW_CENTER[anchorPwCh] + ")" +
                   "; aborting (previous table kept)");
    return false;
  }
  add_known(anchorFreq, (float)anchorAmp);
  float anchorGapUs = g_lastFreqBisectGapUs;
  Serial.println((String)"[FREQ_TRACE] DCO=" + ctx.dcoIndex +
                 " anchor amp=" + anchorAmp + " freq=" + fmt_freq(anchorFreq) +
                 freq_trace_quality(anchorGapUs, anchorFreq,
                                    g_lastFreqBisectProbes, g_lastSettleChecks));

  // --- Re-anchor at 440 Hz (this run only; do not overwrite manual ampComp440)
  {
    const float target440 = note_to_freq(manual_cal_reference_note);
    const uint16_t storedAmp = anchorAmp;
    float cents = 1200.0f * log2f(anchorFreq / target440);
    // Need ≥2 known points before freq_trace_guess can refine (pre-amp-grid).
    int tries = (knownCount >= 2) ? cal_precision().anchorTries : 0;
    if (tries < 0) tries = 0;

    for (int attempt = 0;
         attempt < tries &&
         fabsf(anchorFreq - target440) > kAnchorToleranceHz;
         ++attempt) {
      if (calibrationCancelRequested) {
        return false;
      }
      float ampGuess = freq_trace_guess(knownFreq, knownAmp, knownCount, target440);
      int32_t ampNext = (int32_t)lroundf(ampGuess);
      if (ampNext < 1) ampNext = 1;
      if (ampNext > (int32_t)DIV_COUNTER) ampNext = (int32_t)DIV_COUNTER;
      if (ampNext == (int32_t)anchorAmp) {
        ampNext += (anchorFreq < target440) ? 1 : -1;
        if (ampNext < 1 || ampNext > (int32_t)DIV_COUNTER) {
          break;
        }
      }

      float found = find_freq_for_duty50(
        (uint16_t)ampNext, target440, kAnchorWindowRatio, true);
      if (found <= 0.0f) {
        Serial.println((String)"[FREQ_TRACE_ANCHOR] DCO=" + ctx.dcoIndex +
                       " no signal at amp=" + ampNext + "; keeping amp=" + anchorAmp);
        break;
      }
      add_known(found, (float)ampNext);

      const float newCents = 1200.0f * log2f(found / target440);
      if (fabsf(newCents) < fabsf(cents)) {
        anchorAmp   = (uint16_t)ampNext;
        anchorFreq  = found;
        anchorGapUs = g_lastFreqBisectGapUs;
        cents       = newCents;
      }
    }

    cents = 1200.0f * log2f(anchorFreq / target440);
    Serial.println((String)"[FREQ_TRACE_ANCHOR] DCO=" + ctx.dcoIndex +
                   " stored=" + storedAmp + " refined=" + anchorAmp +
                   " freq=" + fmt_freq(anchorFreq) + " dev=" + cents + " cents" +
                   " (tol=" + kAnchorToleranceHz + " Hz)" +
                   " gapUs=" + anchorGapUs +
                   " dutyErr=" + duty_err_pct_from_gap(anchorGapUs, anchorFreq) + "%" +
                   " (run-local only; manual ampComp440 not overwritten)");
    (void)storedAmp;
  }

  // Manual-cal low anchor (what the panel/FS actually write for the low stage):
  //   amp  = initManualAmpCompCalibrationVal + manualCalibrationOffset
  //          (LittleFS ManualOffset / PARAM_MANUAL_CALIBRATION_OFFSET)
  //   freq = note played in that stage (manual_DCO_calibration_start_note)
  // Do NOT re-hunt pair 1 — that invented ~10 Hz at bare preset amp 45.
  const int16_t manOff = ctx.manualOffsetByOsc[ctx.dcoIndex];
  const uint16_t initAmp = ctx.initManualAmpByOsc[ctx.dcoIndex];
  int32_t offsetAmp = (int32_t)initAmp + (int32_t)manOff;
  const float nominalHz = note_to_freq(manual_DCO_calibration_start_note);

  const int vtBase = (int)ctx.dcoIndex * (int)chanLevelVoiceDataSize;
  const float storedHz =
    (float)freq_to_amp_comp_array[vtBase + 2 * firstRung] / 100.0f;
  const int32_t storedAmp = freq_to_amp_comp_array[vtBase + 2 * firstRung + 1];
  const bool storedFreqOk =
    (nominalHz > 0.0f) &&
    (storedHz > nominalHz * 0.8f) &&
    (storedHz < nominalHz * 1.25f);
  const bool storedAmpOk =
    (storedAmp > 0) &&
    (storedAmp < (int32_t)anchorAmp) &&
    (storedAmp < (int32_t)DIV_COUNTER);

  int32_t manualAmp = offsetAmp;
  float manualFreq = nominalHz;
  const char *manualSrc = "ManualOffset+note";
  if (manOff != 0) {
    manualAmp = offsetAmp;
    manualFreq = (storedFreqOk && storedAmp == offsetAmp) ? storedHz : nominalHz;
    manualSrc = "ManualOffset";
  } else if (storedAmpOk && storedFreqOk &&
             storedAmp != (int32_t)initManualAmpCompCalibrationValPreset) {
    // Offset is 0/unset but voiceTables pair 1 still holds a prior manual point.
    manualAmp = storedAmp;
    manualFreq = storedHz;
    manualSrc = "voiceTables.pair1";
  } else if (storedAmpOk && storedFreqOk) {
    manualAmp = offsetAmp;
    manualFreq = storedHz;
    manualSrc = "preset+tableFreq";
  }

  if (manualAmp < 1) manualAmp = 1;
  if (manualAmp >= (int32_t)anchorAmp) manualAmp = (int32_t)anchorAmp - 1;
  if (manualAmp < 1) manualAmp = 1;

  Serial.println((String)"[FREQ_TRACE] DCO=" + ctx.dcoIndex +
                 " manual-low-anchor src=" + manualSrc +
                 " init=" + initAmp + " offset=" + manOff +
                 " amp=" + manualAmp + " freq=" + fmt_freq(manualFreq) +
                 " (no re-search)");

  // --- Bootstrap cluster (model only; stay above the manual baseline) -------
  {
    const int nBootstrap =
      (calibrationPrecision == CAL_PRECISION_FAST) ? 2 : 4;
    for (int b = 0; b < nBootstrap; ++b) {
      if (calibrationCancelRequested) {
        return false;
      }
      int32_t amp = lroundf((float)anchorAmp *
                            exp2f((float)kBootstrapSemitones[b] / 12.0f));
      if (amp <= manualAmp || amp >= (int32_t)DIV_COUNTER ||
          amp == (int32_t)anchorAmp) {
        continue;
      }

      float fSeed = freq_trace_guess(knownAmp, knownFreq, knownCount, (float)amp);
      if (fSeed <= 0.0f) fSeed = anchorFreq;
      // Window ≈ one geometric amp step once the grid exists; until then use
      // the classic note interval ratio.
      float found = find_freq_for_duty50((uint16_t)amp, fSeed,
                                         calibration_interval_ratio(), true);
      if (found <= 0.0f) {
        Serial.println((String)"[FREQ_TRACE_BOOT] DCO=" + ctx.dcoIndex +
                       " no signal at amp=" + amp + "; probe skipped");
        continue;
      }
      add_known(found, (float)amp);
      Serial.println((String)"[FREQ_TRACE_BOOT] DCO=" + ctx.dcoIndex +
                     " amp=" + amp + " freq=" + fmt_freq(found) +
                     freq_trace_quality(g_lastFreqBisectGapUs, found,
                                        g_lastFreqBisectProbes,
                                        g_lastSettleChecks));
    }
  }

  if (calibrationCancelRequested) {
    return false;
  }

  // --- Geometric amp grid: A_L … DIV_COUNTER (last rung = full wrap) --------
  // A_L / pair 1 amp = manual calibration baseline (not invented by auto).
  const int32_t A_L = manualAmp;
  const int32_t A_H = (int32_t)DIV_COUNTER;
  uint16_t gridAmp[nRungs];

  if (A_L >= A_H) {
    // Degenerate: only the wrap is usable.
    for (int i = 0; i < nRungs - 1; ++i) {
      int32_t fill = A_H - (nRungs - 1 - i);
      gridAmp[i] = (uint16_t)((fill > 1) ? fill : 1);
    }
    gridAmp[nRungs - 1] = DIV_COUNTER;
  } else {
    const float ratio = powf((float)A_H / (float)A_L, 1.0f / (float)(nRungs - 1));
    for (int k = 0; k < nRungs; ++k) {
      int32_t a = (int32_t)lroundf((float)A_L * powf(ratio, (float)k));
      if (a < 1) a = 1;
      if (a > (int32_t)DIV_COUNTER) a = (int32_t)DIV_COUNTER;
      gridAmp[k] = (uint16_t)a;
    }
    gridAmp[nRungs - 1] = DIV_COUNTER;  // force last rung = wrap (never +1)
  }

  // Strictly increasing below the last rung; last stays DIV_COUNTER.
  for (int k = 1; k < nRungs - 1; ++k) {
    if (gridAmp[k] <= gridAmp[k - 1]) {
      uint32_t next = (uint32_t)gridAmp[k - 1] + 1u;
      if (next >= (uint32_t)DIV_COUNTER) {
        next = (uint32_t)DIV_COUNTER - 1u;
      }
      gridAmp[k] = (uint16_t)next;
    }
    if (gridAmp[k] >= DIV_COUNTER) {
      gridAmp[k] = (uint16_t)(DIV_COUNTER - 1u);
    }
  }
  // Re-walk if clamping broke mono near the top.
  for (int k = nRungs - 2; k >= 1; --k) {
    if (gridAmp[k] >= gridAmp[k + 1]) {
      uint32_t prev = (uint32_t)gridAmp[k + 1] - 1u;
      if (prev < 1u) prev = 1u;
      if (prev <= gridAmp[k - 1]) {
        prev = (uint32_t)gridAmp[k - 1] + 1u;
      }
      if (prev >= (uint32_t)DIV_COUNTER) {
        prev = (uint32_t)DIV_COUNTER - 1u;
      }
      gridAmp[k] = (uint16_t)prev;
    }
  }
  gridAmp[nRungs - 1] = DIV_COUNTER;

  // Nearest-replace ampComp440 into open rungs above pair 1 (never replace
  // the manual baseline rung, never the last / wrap rung unless a440 is wrap).
  {
    const uint16_t a440 = anchorAmp;
    int best = 1;
    uint16_t bestDist = 0xFFFFu;
    const int replaceLast = (a440 == DIV_COUNTER) ? (nRungs - 1) : (nRungs - 2);
    for (int k = 1; k <= replaceLast; ++k) {
      const uint16_t d = (gridAmp[k] > a440) ? (gridAmp[k] - a440)
                                             : (a440 - gridAmp[k]);
      if (d < bestDist) {
        bestDist = d;
        best = k;
      }
    }
    if (a440 >= 1 && a440 <= DIV_COUNTER && best >= 1) {
      gridAmp[best] = a440;
      // Restore mono around the replaced slot; keep rung 0 = manual amp.
      for (int k = best + 1; k < nRungs - 1; ++k) {
        if (gridAmp[k] <= gridAmp[k - 1]) {
          uint32_t next = (uint32_t)gridAmp[k - 1] + 1u;
          if (next >= (uint32_t)DIV_COUNTER) next = (uint32_t)DIV_COUNTER - 1u;
          gridAmp[k] = (uint16_t)next;
        }
      }
      for (int k = best - 1; k >= 1; --k) {
        if (gridAmp[k] >= gridAmp[k + 1]) {
          uint32_t prev = (uint32_t)gridAmp[k + 1] - 1u;
          if (prev <= (uint32_t)manualAmp) prev = (uint32_t)manualAmp + 1u;
          gridAmp[k] = (uint16_t)prev;
        }
      }
      gridAmp[nRungs - 1] = DIV_COUNTER;
    }
    gridAmp[0] = (uint16_t)manualAmp;
    if (nRungs > 1 && gridAmp[1] <= gridAmp[0]) {
      uint32_t next = (uint32_t)gridAmp[0] + 1u;
      if (next >= (uint32_t)DIV_COUNTER) next = (uint32_t)DIV_COUNTER - 1u;
      gridAmp[1] = (uint16_t)next;
    }
  }

  const float ampStepRatio = (A_L > 0 && A_H > A_L)
    ? powf((float)A_H / (float)A_L, 1.0f / (float)(nRungs - 1))
    : calibration_interval_ratio();
  // Search window: one geometric step, floored at the manual-note window.
  float gridWindow = ampStepRatio;
  if (gridWindow < kManualNoteWindowRatio) {
    gridWindow = kManualNoteWindowRatio;
  }

  // Approximate cents/step (f∝A) — logged only; CAL_REPORT uses amp-grid label.
  const float stepCents = 1200.0f * log2f(fmaxf(ampStepRatio, 1.0001f));

  // Index of the grid amp nearest the 440 Hz anchor — measure ups from here.
  int anchorIdx = 0;
  {
    uint16_t bestDist = 0xFFFFu;
    for (int k = 0; k < nRungs; ++k) {
      const uint16_t d = (gridAmp[k] > anchorAmp) ? (gridAmp[k] - anchorAmp)
                                                  : (anchorAmp - gridAmp[k]);
      if (d < bestDist) {
        bestDist = d;
        anchorIdx = k;
      }
    }
  }
  calReportAnchorPair = firstRung + anchorIdx;

  Serial.println((String)"[FREQ_TRACE] DCO=" + ctx.dcoIndex +
                 " amp-grid A_L=" + A_L + " A_H=" + A_H +
                 " rungs=" + nRungs + " stepRatio=" + ampStepRatio +
                 " ~" + stepCents + " cents anchorIdx=" + anchorIdx +
                 " ampComp440=" + anchorAmp +
                 " lastRungAmp=" + gridAmp[nRungs - 1]);

  for (int k = 0; k < nRungs; ++k) {
    ampByPair[firstRung + k] = gridAmp[k];
  }
  // Pair 1 amp = manual-cal low anchor (fixed). Freq is measured AFTER downs
  // with a seed from pair 2 / measured slope — not a cold nominal hunt, and
  // not added to known[] until measured (nominal noteFreq is not on f∝A).
  gridAmp[0] = (uint16_t)manualAmp;
  ampByPair[firstRung] = (uint16_t)manualAmp;
  freqByPair[firstRung] = manualFreq;  // placeholder for pair2 targeting only
  Serial.println((String)"[FREQ_TRACE] DCO=" + ctx.dcoIndex +
                 " pair=" + firstRung + " amp=" + manualAmp +
                 " manual-amp pinned; freq to measure after downs"
                 " (nominal=" + fmt_freq(manualFreq) + ")");

  // One geometric frequency step above the manual note (same stepRatio).
  const float fTargetPair2 = manualFreq * ampStepRatio;

  // Measure one grid amp: seed freq-for-amp from measured-only known[].
  // Pair 1 (k==0) is already pinned — callers must not invoke this for k==0.
  auto measure_grid_amp = [&](int k) -> bool {
    if (calibrationCancelRequested) {
      return false;
    }
    if (k <= 0) {
      return true;  // pair 1 already pinned from manual cal
    }
    const int pair = firstRung + k;
    const uint16_t amp = gridAmp[k];
    // Seed from measured points only (manual pin is not in known[]).
    float fSeed = freq_trace_guess(knownAmp, knownFreq, knownCount, (float)amp);
    float window = gridWindow;
    bool useFine = false;
    if (amp == DIV_COUNTER) {
      useFine = (calibrationPrecision != CAL_PRECISION_FAST);
      const float fPower = freq_trace_power_seed(knownFreq, knownAmp, knownCount,
                                                 (float)DIV_COUNTER);
      const float fQuad  = freq_trace_guess(knownAmp, knownFreq, knownCount,
                                            (float)DIV_COUNTER);
      fSeed = (fPower > 0.0f) ? fPower : fQuad;
      if (fPower > 0.0f && fQuad > 0.0f) {
        const float disagreeCents = fabsf(1200.0f * log2f(fQuad / fPower));
        if (disagreeCents > kEndpointSeedAgreeCents) {
          fSeed = fminf(fPower, fQuad);
        }
      }
      window = kTopEndpointWindowRatio;
      if (fSeed <= 0.0f && knownCount > 0) {
        // Fall back: scale from highest known amp.
        int iMax = 0;
        for (int i = 1; i < knownCount; ++i) {
          if (knownAmp[i] > knownAmp[iMax]) iMax = i;
        }
        if (knownAmp[iMax] > 0.0f) {
          fSeed = knownFreq[iMax] * ((float)DIV_COUNTER / knownAmp[iMax]);
        }
      }
    } else if (k == 1) {
      // Pair 2: seed at one geometric freq step above the manual note.
      fSeed = fTargetPair2;
    } else if (k + 1 < nRungs && freqByPair[firstRung + k + 1] > 0.0f) {
      // Low rungs: step down from the next higher measured pair.
      const float fFromAbove =
        freqByPair[firstRung + k + 1] / fmaxf(ampStepRatio, 1.001f);
      if (!(fSeed > 0.0f) || fSeed <= manualFreq) {
        fSeed = fFromAbove;
      }
    }
    if (fSeed <= 0.0f) {
      fSeed = note_to_freq(manual_cal_reference_note) *
              ((float)amp / fmaxf((float)anchorAmp, 1.0f));
    }

    float found;
    {
      CalPrecisionOverride fineForTop(
        useFine ? CAL_PRECISION_FINE : calibrationPrecision);
      found = find_freq_for_duty50(amp, fSeed, window, true);
      if (!(found > 0.0f) && amp == DIV_COUNTER && !calibrationCancelRequested) {
        // One retry with a wider window from the previous rung's freq.
        float fRetry = fSeed;
        if (k > 0 && freqByPair[firstRung + k - 1] > 0.0f) {
          fRetry = freqByPair[firstRung + k - 1] * ampStepRatio;
        }
        found = find_freq_for_duty50(amp, fRetry, kBottomEndpointWindowRatio, true);
      }
    }
    if (calibrationCancelRequested) {
      return false;
    }
    if (!(found > 0.0f)) {
      Serial.println((String)"[FREQ_TRACE_GUARD] DCO=" + ctx.dcoIndex +
                     " no signal at grid amp=" + amp + " pair=" + pair +
                     "; aborting (previous table kept)");
      return false;
    }
    // Keep table mono in frequency if a noisy top reading undershoots.
    if (k > 0 && found <= freqByPair[firstRung + k - 1]) {
      found = freqByPair[firstRung + k - 1] * fmaxf(ampStepRatio, 1.001f);
      Serial.println((String)"[FREQ_TRACE_GUARD] DCO=" + ctx.dcoIndex +
                     " pair=" + pair + " freq clamped above previous for mono");
    }

    freqByPair[pair] = found;
    ampByPair[pair]  = amp;  // exactly the grid amp (DIV_COUNTER on last)
    add_known(found, (float)amp);

    const uint8_t src = (amp == DIV_COUNTER) ? (uint8_t)CAL_SRC_ENDPOINT_FULL
                      : (amp == anchorAmp)   ? (uint8_t)CAL_SRC_ANCHOR
                                             : (uint8_t)CAL_SRC_RUNG;
    cal_report_set_pair_from_gap(pair, g_lastFreqBisectGapUs, found, src);
    Serial.println((String)"[FREQ_TRACE] DCO=" + ctx.dcoIndex +
                   " pair=" + pair + " amp=" + amp +
                   " freq=" + fmt_freq(found) +
                   freq_trace_quality(g_lastFreqBisectGapUs, found,
                                      g_lastFreqBisectProbes,
                                      g_lastSettleChecks));
    return true;
  };

  // Ups from near-440 toward DIV_COUNTER, then lows toward pair 2.
  // Pair 1 stays the pinned manual-cal point (never searched).
  const int upStart = (anchorIdx < 1) ? 1 : anchorIdx;
  for (int k = upStart; k < nRungs; ++k) {
    if (!measure_grid_amp(k)) {
      return false;
    }
  }

  // Retarget pair-2 amp after ups: blind A_L*ratio lands near the manual note
  // because the pinned (noteFreq, amp) is not on f∝A. If the geometric amp's
  // predicted freq (measured slope only) is within half a step of pair 1,
  // choose amp for fTarget = manualFreq * stepRatio from that slope instead.
  if (nRungs >= 3 && upStart > 1) {
    const uint16_t geomAmp2 = gridAmp[1];
    const float fPredGeom =
      freq_trace_guess(knownAmp, knownFreq, knownCount, (float)geomAmp2);
    const float halfStep = powf(fmaxf(ampStepRatio, 1.001f), 0.5f);
    const bool collapses = !(fPredGeom > manualFreq * halfStep);

    if (collapses) {
      float ampGuess = freq_trace_guess(knownFreq, knownAmp, knownCount,
                                        fTargetPair2);
      int32_t a2;
      if (ampGuess > (float)manualAmp) {
        a2 = (int32_t)lroundf(ampGuess);
      } else {
        // Fallback: scale nearest measured amp by fTarget / fMeasured.
        int iNear = -1;
        for (int i = 0; i < knownCount; ++i) {
          if (!(knownFreq[i] > 0.0f) || !(knownAmp[i] > 0.0f)) continue;
          if (iNear < 0 ||
              fabsf(logf(knownFreq[i] / fTargetPair2)) <
                fabsf(logf(knownFreq[iNear] / fTargetPair2))) {
            iNear = i;
          }
        }
        if (iNear >= 0) {
          a2 = (int32_t)lroundf(knownAmp[iNear] *
                                (fTargetPair2 / knownFreq[iNear]));
        } else {
          a2 = (int32_t)geomAmp2;
        }
      }

      int32_t aLo = manualAmp + 1;
      int32_t aHi = (upStart < nRungs)
                      ? ((int32_t)gridAmp[upStart] - 1)
                      : ((int32_t)DIV_COUNTER - 1);
      if (aHi <= aLo) aHi = aLo + 1;
      if (a2 < aLo) a2 = aLo;
      if (a2 > aHi) a2 = aHi;

      Serial.println((String)"[FREQ_TRACE] DCO=" + ctx.dcoIndex +
                     " pair2 amp retarget geom=" + geomAmp2 +
                     " -> " + a2 +
                     " fTarget=" + fmt_freq(fTargetPair2) +
                     " fPredGeom=" +
                     ((fPredGeom > 0.0f) ? fmt_freq(fPredGeom) : String("n/a")) +
                     " (collapsed into pair1)");
      gridAmp[1] = (uint16_t)a2;
      ampByPair[firstRung + 1] = (uint16_t)a2;

      // Keep unmeasured low rungs (2 .. upStart-1) strictly increasing.
      for (int k = 2; k < upStart && k < nRungs - 1; ++k) {
        if (gridAmp[k] <= gridAmp[k - 1]) {
          uint32_t next = (uint32_t)gridAmp[k - 1] + 1u;
          if (next >= (uint32_t)gridAmp[upStart]) {
            next = (uint32_t)gridAmp[upStart] - 1u;
          }
          if (next <= gridAmp[k - 1]) {
            next = (uint32_t)gridAmp[k - 1] + 1u;
          }
          if (next >= (uint32_t)DIV_COUNTER) {
            next = (uint32_t)DIV_COUNTER - 1u;
          }
          gridAmp[k] = (uint16_t)next;
          ampByPair[firstRung + k] = gridAmp[k];
        }
      }
    }
  }

  for (int k = upStart - 1; k >= 1; --k) {
    if (!measure_grid_amp(k)) {
      return false;
    }
  }

  // Pair 1: keep manual amp; measure freq now (seed from pair 2 / measured slope).
  {
    ampByPair[firstRung] = (uint16_t)manualAmp;
    gridAmp[0] = (uint16_t)manualAmp;

    float fSeed = 0.0f;
    if (freqByPair[firstRung + 1] > 0.0f) {
      fSeed = freqByPair[firstRung + 1] / fmaxf(ampStepRatio, 1.001f);
    }
    if (!(fSeed > 0.0f)) {
      fSeed = freq_trace_guess(knownAmp, knownFreq, knownCount, (float)manualAmp);
    }
    if (!(fSeed > 0.0f)) {
      fSeed = manualFreq;  // last resort: nominal note
    }
    // Keep seed below pair 2 so the hunt stays in the low band.
    if (freqByPair[firstRung + 1] > 0.0f &&
        fSeed >= freqByPair[firstRung + 1]) {
      fSeed = freqByPair[firstRung + 1] / fmaxf(ampStepRatio, 1.001f);
    }

    float found = find_freq_for_duty50((uint16_t)manualAmp, fSeed, gridWindow,
                                       true);
    if (calibrationCancelRequested) {
      return false;
    }
    if (!(found > 0.0f)) {
      Serial.println((String)"[FREQ_TRACE_GUARD] DCO=" + ctx.dcoIndex +
                     " no signal at manual amp=" + manualAmp +
                     "; keeping nominal " + fmt_freq(manualFreq));
      found = manualFreq;
      cal_report_set_pair(firstRung, kCalDutyErrUnknown, CAL_SRC_MANUAL);
    } else {
      // Stay strictly below pair 2 for table mono.
      if (freqByPair[firstRung + 1] > 0.0f &&
          found >= freqByPair[firstRung + 1]) {
        found = freqByPair[firstRung + 1] / fmaxf(ampStepRatio, 1.001f);
        Serial.println((String)"[FREQ_TRACE_GUARD] DCO=" + ctx.dcoIndex +
                       " pair=1 freq clamped below pair 2 for mono");
      }
      cal_report_set_pair_from_gap(firstRung, g_lastFreqBisectGapUs, found,
                                   CAL_SRC_MANUAL);
      Serial.println((String)"[FREQ_TRACE] DCO=" + ctx.dcoIndex +
                     " pair=" + firstRung + " amp=" + manualAmp +
                     " manual freq=" + fmt_freq(found) +
                     " (measured after downs, seed=" + fmt_freq(fSeed) + ")" +
                     freq_trace_quality(g_lastFreqBisectGapUs, found,
                                        g_lastFreqBisectProbes,
                                        g_lastSettleChecks));
    }
    freqByPair[firstRung] = found;
    ampByPair[firstRung] = (uint16_t)manualAmp;
    // Measured point may feed amp0 fit; still was not used to seed pair 2.
    add_known(found, (float)manualAmp);
  }

  // No sentinel: lastRung already holds the measured DIV_COUNTER point.
  ampByPair[lastRung] = DIV_COUNTER;

  if (calibrationCancelRequested) {
    return false;
  }

  // --- Pair 0: amp comp 0 (store floor 0.1 Hz) ------------------------------
  // Extrapolate from measured low grid rungs (pair 1 = low-freq anchor first).
  const float firstPairHz = freqByPair[firstRung];
  const FreqSearchBounds f0Bounds = amp0_search_band(firstPairHz);
  const float            f0FloorHz = f0Bounds.loHz;
  const float            f0CeilHz  = f0Bounds.hiHz;

  float lowAmp[kAmp0FitPoints + 3];
  float lowFreq[kAmp0FitPoints + 3];
  int   lowCount = 0;
  for (int p = firstRung; p <= lastRung && lowCount < (int)(sizeof(lowAmp) / sizeof(lowAmp[0])); ++p) {
    if (!(ampByPair[p] > 0) || !(freqByPair[p] > 0.0f)) continue;
    lowAmp[lowCount]  = (float)ampByPair[p];
    lowFreq[lowCount] = freqByPair[p];
    ++lowCount;
  }

  float f0Model = amp0_fit_freq(lowAmp, lowFreq, lowCount);
  if (!(f0Model > 0.0f) && lowCount >= 2) {
    // Linear through the two lowest measured rungs (pair 1, pair 2).
    const float a1 = (float)ampByPair[firstRung];
    const float f1 = freqByPair[firstRung];
    const float a2 = (float)ampByPair[firstRung + 1];
    const float f2 = freqByPair[firstRung + 1];
    if (a2 > a1 && f2 > f1 && a1 > 0.0f) {
      const float slope = (f2 - f1) / (a2 - a1);
      f0Model = f1 - slope * a1;
    }
  }
  if (!(f0Model > 0.0f)) {
    f0Model = freq_trace_guess(knownAmp, knownFreq, knownCount, 0.0f);
  }

  float f0Est = f0Model;
  const bool amp0Calc = (autotuneAmp0Mode == AMP0_MODE_CALC) ||
                        (calibrationPrecision == CAL_PRECISION_FAST);
  if (amp0Calc) {
    // Keep only a sane extrapolation strictly below pair 1. Mid-band
    // intercepts (~7 Hz) crowd the low-freq anchor — fall back to the
    // intentional store floor instead of sqrt(band) / ceil clamps.
    const bool sane = (f0Est > 0.0f) &&
                      (f0Est < firstPairHz) &&
                      (f0Est < kAmp0MinFreqHz);
    if (!sane || f0Est < kAmp0StoreFloorHz) {
      f0Est = kAmp0StoreFloorHz;
    }
    cal_report_set_pair(0, kCalDutyErrUnknown, CAL_SRC_FILLED);
    Serial.println((String)"[FREQ_TRACE] DCO=" + ctx.dcoIndex +
                   " bottom endpoint calculated: " + fmt_freq(f0Est) +
                   " Hz (amp-0 hunt skipped, " +
                   ((calibrationPrecision == CAL_PRECISION_FAST)
                      ? "FAST run"
                      : "CALC mode; cmd 40 to measure") +
                   "; pair1=" + fmt_freq(firstPairHz) + ")");
  } else {
    {
      const float raw = f0Est;
      if (!(f0Est > 0.0f)) {
        f0Est = sqrtf(f0FloorHz * f0CeilHz);
      } else if (f0Est < f0FloorHz) {
        f0Est = f0FloorHz;
      } else if (f0Est > f0CeilHz) {
        f0Est = f0CeilHz;
      }
      if (f0Est != raw) {
        Serial.println((String)"[FREQ_TRACE] DCO=" + ctx.dcoIndex +
                       " bottom endpoint seed " + fmt_freq(raw) + " -> " +
                       fmt_freq(f0Est) + " Hz (band " + f0FloorHz + ".." +
                       f0CeilHz + ")");
      }
    }
    {
      float found = measure_lowest_freq_at_amp0(f0Est, &f0Bounds);
      const float foundErr = duty_err_pct_from_gap(g_lastFreqBisectGapUs, found);
      if (found >= f0FloorHz && found <= f0CeilHz &&
          fabsf(foundErr) <= kEndpointAcceptDutyPct) {
        cal_report_set_pair_from_gap(0, g_lastFreqBisectGapUs, found,
                                     CAL_SRC_ENDPOINT_AMP0);
        Serial.println((String)"[FREQ_TRACE] DCO=" + ctx.dcoIndex +
                       " bottom endpoint amp=0 freq=" + fmt_freq(found) +
                       freq_trace_quality(g_lastFreqBisectGapUs, found,
                                          g_lastFreqBisectProbes,
                                          g_lastSettleChecks) +
                       " (seed=" + f0Est + ")");
        f0Est = found;
      } else {
        float stored = g_lastAmp0ScanSeedHz;
        const char *srcName = "scan secant";
        if (!(stored > 0.0f)) {
          stored = f0Model;
          srcName = "model estimate";
        }
        if (!(stored > 0.0f) || stored >= firstPairHz ||
            stored >= kAmp0MinFreqHz) {
          stored = kAmp0StoreFloorHz;
          srcName = "store floor";
        }
        if (stored < kAmp0StoreFloorHz) stored = kAmp0StoreFloorHz;
        if (stored > f0CeilHz) stored = f0CeilHz;
        f0Est = stored;
        cal_report_set_pair(0, kCalDutyErrUnknown, CAL_SRC_FILLED);
        Serial.println((String)"[FREQ_TRACE_GUARD] DCO=" + ctx.dcoIndex +
                       " bottom endpoint rejected: best " +
                       ((found > 0.0f) ? fmt_freq(found) : String("n/a")) +
                       " Hz; storing the " + srcName + " " + fmt_freq(f0Est));
      }
    }
  }
  if (f0Est < kAmp0StoreFloorHz || f0Est >= firstPairHz) {
    f0Est = kAmp0StoreFloorHz;
  }
  freqByPair[0] = f0Est;
  ampByPair[0]  = 0;

  // --- Emit (hard clamp: never DIV_COUNTER+1; last pair owns full scale) ----
  ampByPair[lastRung] = DIV_COUNTER;
  for (int p = 1; p < lastRung; ++p) {
    if (ampByPair[p] >= DIV_COUNTER) {
      ampByPair[p] = (uint16_t)(DIV_COUNTER - 1u);
    }
  }
  for (int p = 0; p < numPairs; ++p) {
    uint32_t a = ampByPair[p];
    if (a > (uint32_t)DIV_COUNTER) {
      a = (uint32_t)DIV_COUNTER;
    }
    ctx.calibrationData[2 * p]     = (uint32_t)(freqByPair[p] * 100.0f);
    ctx.calibrationData[2 * p + 1] = a;
  }

  return cal_table_is_monotonic(ctx.calibrationData, numPairs, ctx.dcoIndex,
                                "FREQ_TRACE_ERROR");
}

// =============================================================================
// Calibration Routine C: Fine Table Refinement
// =============================================================================

bool refine_DCO_amp_table(DCOCalibrationContext& ctx) {
  constexpr int numPairs = (int)(chanLevelVoiceDataSize / 2);
  const int base = (int)ctx.dcoIndex * (int)chanLevelVoiceDataSize;

  float    storedFreq[numPairs];
  uint16_t storedAmp[numPairs];
  for (int p = 0; p < numPairs; ++p) {
    int32_t fx100 = freq_to_amp_comp_array[base + 2 * p];
    int32_t a     = freq_to_amp_comp_array[base + 2 * p + 1];
    if (a < 0) a = 0;
    if (a > (int32_t)DIV_COUNTER) a = (int32_t)DIV_COUNTER;
    storedFreq[p] = (fx100 > 0) ? ((float)fx100 / 100.0f) : 0.0f;
    storedAmp[p]  = (uint16_t)a;
  }

  int topPair = -1;
  for (int p = 1; p < numPairs; ++p) {
    if (storedAmp[p] >= DIV_COUNTER) { topPair = p; break; }
  }

  if (topPair < 4) return false;

  float refinedFreq[numPairs];
  for (int p = 0; p < numPairs; ++p) refinedFreq[p] = storedFreq[p];

  // If Pair 0 has AMP=0, defer it to the end. If it has a non-zero AMP, refine it normally.
  int startP = (storedAmp[0] == 0) ? 1 : 0;

  for (int p = startP; p <= topPair; ++p) {
    if (calibrationCancelRequested) return false;

    float found = find_freq_for_duty50(storedAmp[p], storedFreq[p], 1.02f, true);

    if (found <= 0.0f) {
      cal_report_set_pair(p, kCalDutyErrUnknown, CAL_SRC_FILLED);
      continue;
    }

    refinedFreq[p] = found;
    cal_report_set_pair_from_gap(p, g_lastFreqBisectGapUs, found, CAL_SRC_REFINED);
  }

  for (int p = topPair + 1; p < numPairs; ++p) {
    cal_report_set_pair(p, kCalDutyErrUnknown, CAL_SRC_SENTINEL);
  }

  // =========================================================================
  // PAIR 0 (AMP 0) REFINEMENT & CALCULATION (EXECUTED LAST)
  // =========================================================================
  if (storedAmp[0] == 0) {
    float maxF0 = refinedFreq[1] * 0.95f;
    
    // 1. Math Model: 3-point quadratic interpolation using refined Pairs 1, 2, and 3
    float f0Est = quadraticInterpolation(
      (float)storedAmp[1], refinedFreq[1],
      (float)storedAmp[2], refinedFreq[2],
      (float)storedAmp[3], refinedFreq[3],
      0.0f
    );

    // Fallback: If noise makes the parabola curve upwards or negative, use linear slope
    if (f0Est <= 0.0f || f0Est > maxF0) {
      float slope = (refinedFreq[2] - refinedFreq[1]) / (float)(storedAmp[2] - storedAmp[1]);
      f0Est = refinedFreq[1] - slope * (float)storedAmp[1];
    }
    
    if (f0Est < kAmp0StoreFloorHz) f0Est = kAmp0StoreFloorHz;
    if (f0Est > maxF0)            f0Est = maxF0;

    // 2. Measure or Extrapolate based on the system flag
    if (autotuneAmp0Mode != AMP0_MODE_CALC) {
      FreqSearchBounds f0Bounds = { 0.5f, refinedFreq[1] * 0.98f };
      float found = find_freq_for_duty50(0, f0Est, kBottomEndpointWindowRatio, true, &f0Bounds);
      float err = duty_err_pct_from_gap(g_lastFreqBisectGapUs, found);

      if (found >= f0Bounds.loHz && found < refinedFreq[1] && fabsf(err) <= (kEndpointAcceptDutyPct * 2.0f)) {
        refinedFreq[0] = found;
        cal_report_set_pair_from_gap(0, g_lastFreqBisectGapUs, found, CAL_SRC_REFINED);
      } else {
        refinedFreq[0] = f0Est;
        cal_report_set_pair(0, kCalDutyErrUnknown, CAL_SRC_FILLED);
      }
    } else {
      refinedFreq[0] = f0Est;
      cal_report_set_pair(0, kCalDutyErrUnknown, CAL_SRC_FILLED);
    }
  }

  for (int p = 0; p < numPairs; ++p) {
    if (p > topPair) {
      ctx.calibrationData[2 * p]     = (uint32_t)freq_to_amp_comp_array[base + 2 * p];
      ctx.calibrationData[2 * p + 1] = (uint32_t)freq_to_amp_comp_array[base + 2 * p + 1];
    } else {
      ctx.calibrationData[2 * p]     = (uint32_t)(refinedFreq[p] * 100.0f);
      ctx.calibrationData[2 * p + 1] = storedAmp[p];
    }
  }

  return cal_table_is_monotonic(ctx.calibrationData, numPairs, ctx.dcoIndex, "CAL_REFINE_ERROR");
}

#endif  // __AUTOTUNE_SEARCH_IMPL_H__
