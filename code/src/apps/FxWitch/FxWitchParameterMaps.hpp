/*
MIT License
Copyright (c) 2025 Bastl Instruments
*/

#pragma once

#include "common/config.hpp"
#include "common/utils.hpp"
#include "common/core/Hardware.hpp"
#include "common/dsp/math/math_utils.hpp"
#include "common/dsp/math/qmath.hpp"

namespace kastle2
{

// ── Global ────────────────────────────────────────────────────────────────────

static constexpr float kFxWitchFeedbackFilterHpFreq = 50.f;
static constexpr float kFxWitchFeedbackFilterLpFreq = 15000.f;

static constexpr auto kMapGlobalDryWet = MapDef<q15_t, 2>{
    {POT_MIN, POT_MAX},
    {Q15_ZERO, Q15_MAX}};

// ── RESONATOR ─────────────────────────────────────────────────────────────────

// TIME → fundamental frequency (Hz), log-ish curve
static constexpr auto kMapResonatorFreq = MapDef<float, 5>{
    {pot(0.0f), pot(0.15f), pot(0.4f), pot(0.75f), pot(1.0f)},
    {40.f, 100.f, 400.f, 2000.f, 7000.f}};

// FEEDBACK → SVF resonance 0–0.97
static constexpr auto kMapResonatorResonance = MapDef<float, 2>{
    {pot(0.0f), pot(1.0f)},
    {0.0f, 0.97f}};

// STEREO → L/R frequency detune ratio (-4 % … +4 %)
static constexpr auto kMapResonatorStereoDetune = MapDef<float, 3>{
    {pot(0.0f), pot(0.5f), pot(1.0f)},
    {-0.04f, 0.0f, 0.04f}};

// FILTER → harmonic stretch factor (1.0 = pure integer, 2.0 = very stretched)
static constexpr auto kMapResonatorSpread = MapDef<float, 4>{
    {pot(0.0f), pot(0.33f), pot(0.67f), pot(1.0f)},
    {1.0f, 1.5f, 2.0f, 2.756f}};

// ── STRINGER ──────────────────────────────────────────────────────────────────

// TIME → delay length in samples (frequency = SR / samples)
// Max 2000 samples ≈ 22 Hz minimum pitch
static constexpr auto kMapStringerDelaySamples = MapDef<size_t, 5>{
    {pot(0.0f), pot(0.25f), pot(0.5f), pot(0.75f), pot(1.0f)},
    {2000, 800, 300, 110, 25}};

// FEEDBACK → loop gain (decay)
static constexpr auto kMapStringerLoopGain = MapDef<q15_t, 3>{
    {pot(0.0f), pot(0.6f), pot(1.0f)},
    {q15(0.85f), q15(0.96f), q15(0.999f)}};

// FILTER → brightness (LP coefficient: 0=bright, 1=dark)
static constexpr auto kMapStringerBrightness = MapDef<q15_t, 3>{
    {pot(0.0f), pot(0.5f), pot(1.0f)},
    {q15(0.05f), q15(0.45f), q15(0.92f)}};

// STEREO → right channel delay offset (ratio applied to left length)
static constexpr auto kMapStringerStereoRatio = MapDef<float, 3>{
    {pot(0.0f), pot(0.5f), pot(1.0f)},
    {0.97f, 1.0f, 1.03f}};

// AMOUNT → excitation amount from input
static constexpr auto kMapStringerExcitation = MapDef<q15_t, 3>{
    {pot(0.0f), pot(0.5f), pot(1.0f)},
    {q15(0.01f), q15(0.12f), q15(0.5f)}};

// ── REVERB ────────────────────────────────────────────────────────────────────

// Comb filter delay lengths at 44000 Hz, stereo pairs
static constexpr size_t kReverbCombLengthsL[4] = {1114, 1185, 1274, 1353};
static constexpr size_t kReverbCombLengthsR[4] = {1136, 1208, 1297, 1376};
static constexpr size_t kReverbApLengthsL[2]   = {555, 440};
static constexpr size_t kReverbApLengthsR[2]   = {555, 440};

// TIME → room size → comb feedback coefficient (0.70–0.98)
static constexpr auto kMapReverbRoomSize = MapDef<float, 3>{
    {pot(0.0f), pot(0.6f), pot(1.0f)},
    {0.70f, 0.88f, 0.98f}};

// FEEDBACK → damping (0=bright, 1=dark)
static constexpr auto kMapReverbDamping = MapDef<float, 2>{
    {pot(0.0f), pot(1.0f)},
    {0.0f, 0.9f}};

// ── SHIMMER ───────────────────────────────────────────────────────────────────

// FEEDBACK → shimmer mix into reverb input (0–0.5)
static constexpr auto kMapShimmerMix = MapDef<float, 2>{
    {pot(0.0f), pot(1.0f)},
    {0.0f, 0.45f}};

// FILTER → shimmer LFO rate 0.1–2 Hz
static constexpr auto kMapShimmerRate = MapDef<float, 3>{
    {pot(0.0f), pot(0.5f), pot(1.0f)},
    {0.1f, 0.5f, 2.0f}};

// SIZE of the shimmer pitch buffer
static constexpr size_t kShimmerBufSize = 512;

// ── PINGER ────────────────────────────────────────────────────────────────────

// TIME → filter frequency (Hz)
static constexpr auto kMapPingerFreq = MapDef<float, 5>{
    {pot(0.0f), pot(0.2f), pot(0.5f), pot(0.8f), pot(1.0f)},
    {50.f, 150.f, 600.f, 2500.f, 8000.f}};

// FEEDBACK → resonance / Q (0–0.99)
static constexpr auto kMapPingerResonance = MapDef<float, 2>{
    {pot(0.0f), pot(1.0f)},
    {0.5f, 0.99f}};

// STEREO → right channel frequency ratio
static constexpr auto kMapPingerStereoRatio = MapDef<float, 3>{
    {pot(0.0f), pot(0.5f), pot(1.0f)},
    {0.90f, 1.0f, 1.11f}};

// Envelope follower threshold for auto-ping (Q15)
static constexpr q15_t kPingerEnvThreshold = q15(0.1f);
// Pinger ADSR timing
static constexpr float kPingerAttack  = 0.001f;
static constexpr float kPingerDecay   = 0.08f;
static constexpr float kPingerRelease = 0.0f;

// ── DISPERSER ─────────────────────────────────────────────────────────────────

static constexpr size_t kDisperserStages = 8;

// TIME → center frequency of all-pass chain (Hz)
static constexpr auto kMapDisperserCenter = MapDef<float, 4>{
    {pot(0.0f), pot(0.33f), pot(0.67f), pot(1.0f)},
    {100.f, 500.f, 2000.f, 8000.f}};

// FEEDBACK → feedback coefficient around the chain (0–0.7)
static constexpr auto kMapDisperserFeedback = MapDef<float, 2>{
    {pot(0.0f), pot(1.0f)},
    {0.0f, 0.7f}};

// FILTER → spread of frequencies across stages (0.5–4 octaves)
static constexpr auto kMapDisperserSpread = MapDef<float, 3>{
    {pot(0.0f), pot(0.5f), pot(1.0f)},
    {0.5f, 2.0f, 4.0f}};

// ── PHASER ────────────────────────────────────────────────────────────────────

static constexpr size_t kPhaserStages = 6;

// TIME → LFO rate (Hz)
static constexpr auto kMapPhaserRate = MapDef<float, 4>{
    {pot(0.0f), pot(0.3f), pot(0.7f), pot(1.0f)},
    {0.05f, 0.5f, 3.0f, 10.0f}};

// FEEDBACK → feedback coefficient (−0.9–0.9)
static constexpr auto kMapPhaserFeedback = MapDef<float, 3>{
    {pot(0.0f), pot(0.5f), pot(1.0f)},
    {-0.9f, 0.0f, 0.9f}};

// FILTER → LFO depth (frequency sweep range as ratio around center)
static constexpr auto kMapPhaserDepth = MapDef<float, 3>{
    {pot(0.0f), pot(0.5f), pot(1.0f)},
    {100.f, 1000.f, 5000.f}};

// Base frequency for phaser notch center
static constexpr float kPhaserBaseFreq = 500.0f;

// STEREO → right LFO phase offset (in normalised 0-1 phase)
static constexpr auto kMapPhaserStereoPhase = MapDef<float, 3>{
    {pot(0.0f), pot(0.5f), pot(1.0f)},
    {0.0f, 0.25f, 0.5f}};

// ── MODAL ─────────────────────────────────────────────────────────────────────

static constexpr size_t kModalResonators = 4;

// TIME → fundamental frequency (Hz)
static constexpr auto kMapModalFreq = MapDef<float, 5>{
    {pot(0.0f), pot(0.2f), pot(0.5f), pot(0.8f), pot(1.0f)},
    {40.f, 120.f, 400.f, 1400.f, 4000.f}};

// FEEDBACK → modal resonance / decay (Q)
static constexpr auto kMapModalResonance = MapDef<float, 2>{
    {pot(0.0f), pot(1.0f)},
    {0.3f, 0.99f}};

// FILTER → material blend
//   0 = marimba/wood, 0.33 = metal bar, 0.67 = glass, 1.0 = drum membrane
static constexpr auto kMapModalMaterial = MapDef<float, 4>{
    {pot(0.0f), pot(0.33f), pot(0.67f), pot(1.0f)},
    {0.0f, 1.0f, 2.0f, 3.0f}};

// Partial frequency ratios for 4 materials × 4 partials
// Row index = material, column = partial number
static constexpr float kModalPartials[4][4] = {
    {1.0f, 3.932f, 9.538f, 17.40f},  // marimba bar
    {1.0f, 2.756f, 5.404f,  8.933f}, // metal bar
    {1.0f, 2.290f, 4.110f,  6.640f}, // glass bowl
    {1.0f, 1.594f, 2.136f,  2.296f}, // drum membrane
};

} // namespace kastle2
