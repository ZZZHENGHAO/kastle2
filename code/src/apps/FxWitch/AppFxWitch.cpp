/*
MIT License
Copyright (c) 2025 Bastl Instruments

FX Witch – spectral & physical-modelling effects for Kastle 2.
8 modes: RESONATOR · STRINGER · REVERB · SHIMMER · PINGER · DISPERSER · PHASER · MODAL
*/

#include "AppFxWitch.hpp"
#include "common/core/Kastle2.hpp"
#include "common/core/MultiCore.hpp"
#include "common/utils.hpp"

#include <algorithm>
#include <cmath>

#include "cc.hpp"

using namespace kastle2;

// ─────────────────────────────────────────────────────────────────────────────
// Init / DeInit
// ─────────────────────────────────────────────────────────────────────────────

void AppFxWitch::Init()
{
    inited_ = false;

    Kastle2::base.SetFeatureEnabled(Base::Feature::AUDIO_CHAIN, false);
    Kastle2::base.GetFakeBlinker().SetEnabled(true);
    Kastle2::base.GetFakeBlinker().SetTempoThreshold(30);
    Kastle2::base.GetFakeBlinker().SetLfoThreshold(q31(0.05f));

    // Common audio state
    input_left_  = Q15_ZERO;
    input_right_ = Q15_ZERO;
    output_left_ = Q15_ZERO;
    output_right_ = Q15_ZERO;
    global_dry_wet_       = Q15_ZERO;
    global_dry_wet_queue_ = Q15_ZERO;
    dry_wet_change_counter_ = 0;
    cv_step_ = 0;
    cv_mode_ = cv_mode_prev_ = cv_mode_in_use_ = 0;
    trigger_trigger_ = clock_trigger_ = time_sh_trigger_ = mode_sh_trigger_ = false;
    trigger_blink_counter_ = 0;
    feedback_volume_ = Q15_ZERO;
    feedback_delay_  = 0;

    // Feedback path
    feedback_delay_left_  = std::make_unique<AdvancedDynamicDelayLine<q15least_t>>(2000);
    feedback_delay_right_ = std::make_unique<AdvancedDynamicDelayLine<q15least_t>>(2000);
    feedback_clip_.SetDrive(Q15_MAX);

    feedback_filter_left_.Init(SAMPLE_RATE);
    feedback_filter_left_.SetFrequency(kFxWitchFeedbackFilterHpFreq);
    feedback_filter_left_.SetResonance(0.f, Svf::ForceValue::TRUE);
    feedback_filter_left_.SetType(Svf::Type::HIGHPASS);
    feedback_filter_left_.SetDrive(1.f);

    feedback_filter_right_.Init(SAMPLE_RATE);
    feedback_filter_right_.SetFrequency(kFxWitchFeedbackFilterHpFreq);
    feedback_filter_right_.SetResonance(0.f, Svf::ForceValue::TRUE);
    feedback_filter_right_.SetType(Svf::Type::HIGHPASS);
    feedback_filter_right_.SetDrive(1.f);

    feedback_filter_lp_left_.Init(SAMPLE_RATE);
    feedback_filter_lp_left_.SetFrequency(kFxWitchFeedbackFilterLpFreq);
    feedback_filter_lp_left_.SetResonance(0.f, Svf::ForceValue::TRUE);
    feedback_filter_lp_left_.SetType(Svf::Type::LOWPASS);
    feedback_filter_lp_left_.SetDrive(1.f);

    feedback_filter_lp_right_.Init(SAMPLE_RATE);
    feedback_filter_lp_right_.SetFrequency(kFxWitchFeedbackFilterLpFreq);
    feedback_filter_lp_right_.SetResonance(0.f, Svf::ForceValue::TRUE);
    feedback_filter_lp_right_.SetType(Svf::Type::LOWPASS);
    feedback_filter_lp_right_.SetDrive(1.f);

    dj_filter_left_.Init(SAMPLE_RATE);
    dj_filter_right_.Init(SAMPLE_RATE);
    dj_filter_left_.SetResonance(0.0f, Svf::ForceValue::TRUE);
    dj_filter_right_.SetResonance(0.0f, Svf::ForceValue::TRUE);
    // Neutral crossfade (bypass position) – each mode uses FILTER for its own purpose
    dj_filter_left_.SetCrossfade(0);
    dj_filter_right_.SetCrossfade(0);

    // LFOs
    lfo_left_.Init(SAMPLE_RATE);
    lfo_right_.Init(SAMPLE_RATE);

    // SVF arrays for RESONATOR / MODAL
    for (size_t i = 0; i < kModalResonators; ++i)
    {
        resonator_svf_left_[i].Init(SAMPLE_RATE);
        resonator_svf_left_[i].SetType(Svf::Type::BANDPASS);
        resonator_svf_left_[i].SetDrive(1.0f);
        resonator_svf_right_[i].Init(SAMPLE_RATE);
        resonator_svf_right_[i].SetType(Svf::Type::BANDPASS);
        resonator_svf_right_[i].SetDrive(1.0f);
    }

    // STRINGER delay lines
    stringer_delay_left_  = std::make_unique<AdvancedDynamicDelayLine<q15least_t>>(2000);
    stringer_delay_right_ = std::make_unique<AdvancedDynamicDelayLine<q15least_t>>(2000);
    stringer_last_left_  = Q15_ZERO;
    stringer_last_right_ = Q15_ZERO;

    // REVERB comb and allpass buffers
    for (size_t i = 0; i < 4; ++i)
    {
        reverb_comb_left_[i].Init(kReverbCombLengthsL[i]);
        reverb_comb_right_[i].Init(kReverbCombLengthsR[i]);
    }
    for (size_t i = 0; i < 2; ++i)
    {
        reverb_ap_left_[i].Init(kReverbApLengthsL[i]);
        reverb_ap_right_[i].Init(kReverbApLengthsR[i]);
    }
    reverb_feedback_ = q15(0.84f);
    reverb_damp1_    = q15(0.8f);
    reverb_damp2_    = q15(0.2f);

    // SHIMMER pitch-shift buffers
    shimmer_buf_left_  = std::make_unique<q15least_t[]>(kShimmerBufSize);
    shimmer_buf_right_ = std::make_unique<q15least_t[]>(kShimmerBufSize);
    std::fill_n(shimmer_buf_left_.get(),  kShimmerBufSize, q15least_t{0});
    std::fill_n(shimmer_buf_right_.get(), kShimmerBufSize, q15least_t{0});
    shimmer_write_left_  = 0;
    shimmer_write_right_ = 0;
    shimmer_read_left_   = 0.0f;
    shimmer_read_right_  = float(kShimmerBufSize / 2);
    shimmer_mix_         = 0.0f;
    shimmer_rate_        = 0.5f;

    // PINGER
    pinger_svf_left_.Init(SAMPLE_RATE);
    pinger_svf_left_.SetType(Svf::Type::BANDPASS);
    pinger_svf_left_.SetDrive(1.0f);
    pinger_svf_right_.Init(SAMPLE_RATE);
    pinger_svf_right_.SetType(Svf::Type::BANDPASS);
    pinger_svf_right_.SetDrive(1.0f);

    pinger_env_left_.Init(SAMPLE_RATE);
    pinger_env_left_.SetAttackTime(kPingerAttack);
    pinger_env_left_.SetDecayTime(kPingerDecay);
    pinger_env_left_.SetSustainLevel(Q31_ZERO);
    pinger_env_left_.SetReleaseTime(kPingerRelease);
    pinger_env_right_.Init(SAMPLE_RATE);
    pinger_env_right_.SetAttackTime(kPingerAttack);
    pinger_env_right_.SetDecayTime(kPingerDecay);
    pinger_env_right_.SetSustainLevel(Q31_ZERO);
    pinger_env_right_.SetReleaseTime(kPingerRelease);

    pinger_follower_left_.Init(SAMPLE_RATE);
    pinger_follower_left_.SetAttackTime(0.002f);
    pinger_follower_left_.SetReleaseTime(0.05f);
    pinger_follower_right_.Init(SAMPLE_RATE);
    pinger_follower_right_.SetAttackTime(0.002f);
    pinger_follower_right_.SetReleaseTime(0.05f);
    pinger_triggered_     = false;
    pinger_prev_env_above_ = false;

    // DISPERSER / PHASER: reset all sections
    for (size_t i = 0; i < kDisperserStages; ++i)
    {
        disperser_left_[i].Reset();
        disperser_right_[i].Reset();
    }
    disperser_feedback_ = disperser_fb_left_ = disperser_fb_right_ = 0.0f;

    for (size_t i = 0; i < kPhaserStages; ++i)
    {
        phaser_left_[i].Reset();
        phaser_right_[i].Reset();
    }
    phaser_feedback_ = phaser_fb_left_ = phaser_fb_right_ = 0.0f;
    phaser_lfo_phase_left_ = phaser_lfo_phase_right_ = 0.0f;

    // Pots
    pots_[Pot::TIME_MOD] = FancyPot::Create(
        {.pot           = Hardware::Pot::POT_1,
         .layer         = Hardware::Layer::NORMAL,
         .initial_value = POT_HALF,
         .midi_cc       = cc::TIME_MOD,
         .deadzone      = true});
    pots_[Pot::FEEDBACK_MOD] = FancyPot::Create(
        {.pot           = Hardware::Pot::POT_2,
         .layer         = Hardware::Layer::NORMAL,
         .initial_value = POT_HALF,
         .midi_cc       = cc::FEEDBACK_MOD,
         .deadzone      = true});
    pots_[Pot::AMOUNT] = FancyPot::Create(
        {.pot           = Hardware::Pot::POT_4,
         .layer         = Hardware::Layer::NORMAL,
         .initial_value = POT_HALF,
         .midi_cc       = cc::AMOUNT});
    pots_[Pot::TIME] = FancyPot::Create(
        {.pot           = Hardware::Pot::POT_5,
         .layer         = Hardware::Layer::NORMAL,
         .initial_value = POT_HALF,
         .midi_cc       = cc::TIME,
         .freeze        = true});
    pots_[Pot::FEEDBACK] = FancyPot::Create(
        {.pot           = Hardware::Pot::POT_6,
         .layer         = Hardware::Layer::NORMAL,
         .initial_value = POT_MIN,
         .midi_cc       = cc::FEEDBACK});

    pots_[Pot::STEREO] = FancyPot::Create(
        {.pot           = Hardware::Pot::POT_2,
         .layer         = Hardware::Layer::SHIFT,
         .initial_value = POT_HALF,
         .midi_cc       = cc::STEREO,
         .freeze        = true});
    pots_[Pot::AMOUNT_MOD] = FancyPot::Create(
        {.pot           = Hardware::Pot::POT_4,
         .layer         = Hardware::Layer::SHIFT,
         .initial_value = POT_MAX,
         .midi_cc       = cc::AMOUNT_MOD});
    pots_[Pot::FILTER] = FancyPot::Create(
        {.pot           = Hardware::Pot::POT_6,
         .layer         = Hardware::Layer::SHIFT,
         .initial_value = POT_HALF,
         .midi_cc       = cc::FILTER,
         .deadzone      = true});

    pots_[Pot::MODE_MOD] = FancyPot::Create(
        {.pot           = Hardware::Pot::POT_4,
         .layer         = Hardware::Layer::MODE,
         .initial_value = POT_MAX,
         .midi_cc       = cc::MODE_MOD});

    for (auto &pot : pots_)
        pot->Init(AUDIO_LOOP_RATE);

    mode_selector_.DisableNextChangeWhen(pots_, kModeShortPressUnder);
    second_core_processed_samples_ = 0;

    mode_selector_.Init();
    mode_ = static_cast<Mode>(mode_selector_.GetMode());
    ModeInit();

    inited_ = true;
}

void AppFxWitch::DeInit()
{
    inited_ = false;
}

// ─────────────────────────────────────────────────────────────────────────────
// Mode initialization
// ─────────────────────────────────────────────────────────────────────────────

void AppFxWitch::ModeInit()
{
    switch (mode_)
    {
    case Mode::RESONATOR: ModeResonatorInit(); break;
    case Mode::STRINGER:  ModeStringerInit();  break;
    case Mode::REVERB:    ModeReverbInit();     break;
    case Mode::SHIMMER:   ModeShimmerInit();    break;
    case Mode::PINGER:    ModePingerInit();     break;
    case Mode::DISPERSER: ModeDisperserInit();  break;
    case Mode::PHASER:    ModePhaserInit();     break;
    case Mode::MODAL:     ModeModalInit();      break;
    default: break;
    }

    uint32_t init_color = kLedColors[mode_];
    Kastle2::hw.SetLed(Hardware::Led::LED_1, init_color);
    Kastle2::hw.SetLed(Hardware::Led::LED_2, init_color);
}

void AppFxWitch::ModeTrigger()
{
    switch (mode_)
    {
    case Mode::STRINGER:
        // Re-excite strings by clearing loop filter state
        stringer_last_left_  = Q15_ZERO;
        stringer_last_right_ = Q15_ZERO;
        break;

    case Mode::PINGER:
        pinger_triggered_ = true;
        break;

    default:
        break;
    }
}

// ── RESONATOR ─────────────────────────────────────────────────────────────────

void AppFxWitch::ModeResonatorInit()
{
    for (size_t i = 0; i < kModalResonators; ++i)
    {
        resonator_svf_left_[i].SetType(Svf::Type::BANDPASS);
        resonator_svf_right_[i].SetType(Svf::Type::BANDPASS);
    }
}

void AppFxWitch::UpdateResonatorFrequencies(float fundamental,
                                             float spread,
                                             float resonance,
                                             float detune)
{
    for (size_t i = 0; i < kModalResonators; ++i)
    {
        float f = fundamental * powf(spread, static_cast<float>(i));
        f = constrain(f, 20.0f, SAMPLE_RATE / 3.0f);
        float f_right = f * (1.0f + detune);
        f_right = constrain(f_right, 20.0f, SAMPLE_RATE / 3.0f);

        resonator_svf_left_[i].SetFrequency(f);
        resonator_svf_left_[i].SetResonance(resonance);
        resonator_svf_right_[i].SetFrequency(f_right);
        resonator_svf_right_[i].SetResonance(resonance);
    }
}

FASTCODE void AppFxWitch::ModeResonator()
{
    q15_t wet_left  = Q15_ZERO;
    q15_t wet_right = Q15_ZERO;

    for (size_t i = 0; i < kModalResonators; ++i)
    {
        wet_left  = q15_add(wet_left,  resonator_svf_left_[i].Process(input_left_));
        wet_right = q15_add(wet_right, resonator_svf_right_[i].Process(input_right_));
    }
    // Scale by 1/kModalResonators (right-shift by 2 for 4 filters)
    output_left_  = wet_left  >> 2;
    output_right_ = wet_right >> 2;
}

// ── STRINGER ──────────────────────────────────────────────────────────────────

void AppFxWitch::ModeStringerInit()
{
    stringer_last_left_  = Q15_ZERO;
    stringer_last_right_ = Q15_ZERO;
    stringer_delay_left_->SetDelay(200);
    stringer_delay_right_->SetDelay(200);
}

FASTCODE void AppFxWitch::ModeStringer()
{
    q15_t out_left  = stringer_delay_left_->Read();
    q15_t out_right = stringer_delay_right_->Read();

    // One-pole LP loop filter: brightness_ controls how bright the string is
    // new_last = brightness * out + (1 - brightness) * last
    stringer_last_left_ = q15_add(
        q15_mult(out_left,  stringer_brightness_),
        q15_mult(stringer_last_left_, q15_inv(stringer_brightness_)));
    stringer_last_right_ = q15_add(
        q15_mult(out_right,  stringer_brightness_),
        q15_mult(stringer_last_right_, q15_inv(stringer_brightness_)));

    // Write: scaled feedback + input excitation
    stringer_delay_left_->Write(
        q15_add(q15_mult(stringer_last_left_,  stringer_feedback_),
                q15_mult(input_left_,          stringer_excitation_)));
    stringer_delay_right_->Write(
        q15_add(q15_mult(stringer_last_right_, stringer_feedback_),
                q15_mult(input_right_,         stringer_excitation_)));

    output_left_  = out_left;
    output_right_ = out_right;
}

// ── REVERB ────────────────────────────────────────────────────────────────────

void AppFxWitch::ModeReverbInit()
{
    // Re-zero all buffers on mode entry
    for (size_t i = 0; i < 4; ++i)
    {
        if (reverb_comb_left_[i].buf)
            std::fill_n(reverb_comb_left_[i].buf.get(),  reverb_comb_left_[i].size,  q15least_t{0});
        if (reverb_comb_right_[i].buf)
            std::fill_n(reverb_comb_right_[i].buf.get(), reverb_comb_right_[i].size, q15least_t{0});
        reverb_comb_left_[i].ptr  = 0;
        reverb_comb_right_[i].ptr = 0;
        reverb_comb_left_[i].filter_store  = Q15_ZERO;
        reverb_comb_right_[i].filter_store = Q15_ZERO;
    }
    for (size_t i = 0; i < 2; ++i)
    {
        if (reverb_ap_left_[i].buf)
            std::fill_n(reverb_ap_left_[i].buf.get(),  reverb_ap_left_[i].size,  q15least_t{0});
        if (reverb_ap_right_[i].buf)
            std::fill_n(reverb_ap_right_[i].buf.get(), reverb_ap_right_[i].size, q15least_t{0});
        reverb_ap_left_[i].ptr  = 0;
        reverb_ap_right_[i].ptr = 0;
    }
}

FASTCODE void AppFxWitch::ModeReverb()
{
    // Input to reverb (scaled down to prevent saturation)
    q15_t in_left  = input_left_  >> 1;
    q15_t in_right = input_right_ >> 1;

    // 4 parallel comb filters
    q15_t sum_left  = Q15_ZERO;
    q15_t sum_right = Q15_ZERO;
    for (size_t i = 0; i < 4; ++i)
    {
        sum_left  = q15_add(sum_left,  reverb_comb_left_[i].Process(in_left,  reverb_feedback_, reverb_damp1_, reverb_damp2_));
        sum_right = q15_add(sum_right, reverb_comb_right_[i].Process(in_right, reverb_feedback_, reverb_damp1_, reverb_damp2_));
    }
    // Scale by 1/4
    sum_left  >>= 2;
    sum_right >>= 2;

    // 2 serial allpass filters
    for (size_t i = 0; i < 2; ++i)
    {
        sum_left  = reverb_ap_left_[i].Process(sum_left);
        sum_right = reverb_ap_right_[i].Process(sum_right);
    }

    output_left_  = sum_left;
    output_right_ = sum_right;
}

// ── SHIMMER ───────────────────────────────────────────────────────────────────

void AppFxWitch::ModeShimmerInit()
{
    ModeReverbInit();
    std::fill_n(shimmer_buf_left_.get(),  kShimmerBufSize, q15least_t{0});
    std::fill_n(shimmer_buf_right_.get(), kShimmerBufSize, q15least_t{0});
    shimmer_write_left_  = 0;
    shimmer_write_right_ = 0;
    shimmer_read_left_   = 0.0f;
    shimmer_read_right_  = float(kShimmerBufSize / 2);
}

FASTCODE void AppFxWitch::ModeShimmer()
{
    // Read pitch-shifted shimmer (two read heads, 2× speed = octave up)
    size_t rl = static_cast<size_t>(shimmer_read_left_)  % kShimmerBufSize;
    size_t rr = static_cast<size_t>(shimmer_read_right_) % kShimmerBufSize;

    q15_t shimmer_left  = shimmer_buf_left_[rl];
    q15_t shimmer_right = shimmer_buf_right_[rr];

    // Fade out over the last 32 samples before the buffer wraps
    float pos_l = shimmer_read_left_;
    float pos_r = shimmer_read_right_;
    // Fade out near the wrap point
    float fade_l = (pos_l < float(kShimmerBufSize - 32)) ? 1.0f : (float(kShimmerBufSize) - pos_l) / 32.0f;
    float fade_r = (pos_r < float(kShimmerBufSize - 32)) ? 1.0f : (float(kShimmerBufSize) - pos_r) / 32.0f;
    shimmer_left  = static_cast<q15_t>(static_cast<float>(shimmer_left)  * fade_l);
    shimmer_right = static_cast<q15_t>(static_cast<float>(shimmer_right) * fade_r);

    // Feed shimmer back into reverb input
    float mix = shimmer_mix_;
    q15_t in_left  = q15_add(input_left_  >> 1, static_cast<q15_t>(static_cast<float>(shimmer_left)  * mix));
    q15_t in_right = q15_add(input_right_ >> 1, static_cast<q15_t>(static_cast<float>(shimmer_right) * mix));

    // Reverb processing
    q15_t sum_left  = Q15_ZERO;
    q15_t sum_right = Q15_ZERO;
    for (size_t i = 0; i < 4; ++i)
    {
        sum_left  = q15_add(sum_left,  reverb_comb_left_[i].Process(in_left,  reverb_feedback_, reverb_damp1_, reverb_damp2_));
        sum_right = q15_add(sum_right, reverb_comb_right_[i].Process(in_right, reverb_feedback_, reverb_damp1_, reverb_damp2_));
    }
    sum_left  >>= 2;
    sum_right >>= 2;
    for (size_t i = 0; i < 2; ++i)
    {
        sum_left  = reverb_ap_left_[i].Process(sum_left);
        sum_right = reverb_ap_right_[i].Process(sum_right);
    }

    // Write reverb output into shimmer pitch-shift buffer
    shimmer_buf_left_[shimmer_write_left_]   = static_cast<q15least_t>(sum_left);
    shimmer_buf_right_[shimmer_write_right_] = static_cast<q15least_t>(sum_right);
    shimmer_write_left_  = (shimmer_write_left_  + 1) % kShimmerBufSize;
    shimmer_write_right_ = (shimmer_write_right_ + 1) % kShimmerBufSize;

    // Advance read pointers at 2× speed (octave up)
    shimmer_read_left_  += 2.0f;
    shimmer_read_right_ += 2.0f;
    if (shimmer_read_left_  >= float(kShimmerBufSize)) shimmer_read_left_  -= float(kShimmerBufSize);
    if (shimmer_read_right_ >= float(kShimmerBufSize)) shimmer_read_right_ -= float(kShimmerBufSize);

    output_left_  = sum_left;
    output_right_ = sum_right;
}

// ── PINGER ────────────────────────────────────────────────────────────────────

void AppFxWitch::ModePingerInit()
{
    pinger_triggered_      = false;
    pinger_prev_env_above_ = false;
    pinger_env_left_.Reset();
    pinger_env_right_.Reset();
}

FASTCODE void AppFxWitch::ModePinger()
{
    // Envelope followers detect transients
    pinger_follower_left_.Track(q15_abs(input_left_));
    pinger_follower_right_.Track(q15_abs(input_right_));
    q15_t env_l = pinger_follower_left_.GetEnvelope();
    q15_t env_r = pinger_follower_right_.GetEnvelope();

    // Rising edge on follower = auto-trigger
    bool env_above = (env_l > kPingerEnvThreshold || env_r > kPingerEnvThreshold);
    if (env_above && !pinger_prev_env_above_)
    {
        pinger_env_left_.Reset();
        pinger_env_right_.Reset();
        pinger_env_left_.Trigger();
        pinger_env_right_.Trigger();
    }
    pinger_prev_env_above_ = env_above;

    // External trigger override
    if (pinger_triggered_)
    {
        pinger_triggered_ = false;
        pinger_env_left_.Reset();
        pinger_env_right_.Reset();
        pinger_env_left_.Trigger();
        pinger_env_right_.Trigger();
    }

    q15_t env_amp_l = q31_to_q15(pinger_env_left_.Process());
    q15_t env_amp_r = q31_to_q15(pinger_env_right_.Process());

    // Run input through high-Q SVF and multiply by envelope
    q15_t ping_left  = q15_mult(pinger_svf_left_.Process(input_left_),  env_amp_l);
    q15_t ping_right = q15_mult(pinger_svf_right_.Process(input_right_), env_amp_r);

    output_left_  = ping_left;
    output_right_ = ping_right;
}

// ── DISPERSER ─────────────────────────────────────────────────────────────────

void AppFxWitch::ModeDisperserInit()
{
    for (size_t i = 0; i < kDisperserStages; ++i)
    {
        disperser_left_[i].Reset();
        disperser_right_[i].Reset();
    }
    disperser_fb_left_  = 0.0f;
    disperser_fb_right_ = 0.0f;
}

void AppFxWitch::UpdateDisperserCoeffs(float center_freq, float spread_octaves)
{
    for (size_t i = 0; i < kDisperserStages; ++i)
    {
        // Distribute stage frequencies around center_freq over spread_octaves
        float offset_semitones = (static_cast<float>(i) - static_cast<float>(kDisperserStages - 1) * 0.5f)
                                 * spread_octaves * 12.0f / static_cast<float>(kDisperserStages - 1);
        float f = center_freq * powf(2.0f, offset_semitones / 12.0f);
        f = constrain(f, 20.0f, SAMPLE_RATE / 3.0f);
        disperser_left_[i].SetFrequency(f, SAMPLE_RATE);
        disperser_right_[i].SetFrequency(f, SAMPLE_RATE);
    }
}

FASTCODE void AppFxWitch::ModeDisperser()
{
    float left  = q15_to_float(input_left_)  + disperser_fb_left_  * disperser_feedback_;
    float right = q15_to_float(input_right_) + disperser_fb_right_ * disperser_feedback_;

    for (size_t i = 0; i < kDisperserStages; ++i)
    {
        left  = disperser_left_[i].Process(left);
        right = disperser_right_[i].Process(right);
    }

    disperser_fb_left_  = left;
    disperser_fb_right_ = right;

    output_left_  = float_to_q15(left);
    output_right_ = float_to_q15(right);
}

// ── PHASER ────────────────────────────────────────────────────────────────────

void AppFxWitch::ModePhaserInit()
{
    for (size_t i = 0; i < kPhaserStages; ++i)
    {
        phaser_left_[i].Reset();
        phaser_right_[i].Reset();
    }
    phaser_fb_left_        = 0.0f;
    phaser_fb_right_       = 0.0f;
    phaser_lfo_phase_left_ = 0.0f;
    phaser_lfo_phase_right_ = 0.5f;
}

void AppFxWitch::UpdatePhaserCoeffs(float lfo_phase_l, float lfo_phase_r,
                                     float depth, float base_freq)
{
    // LFO sweeps the notch frequency up and down
    float mod_l = sinf(lfo_phase_l * 2.0f * 3.14159265f);
    float mod_r = sinf(lfo_phase_r * 2.0f * 3.14159265f);

    float freq_l = base_freq + depth * mod_l;
    float freq_r = base_freq + depth * mod_r;

    // All 6 stages get linearly-spaced harmonics of the base frequency
    for (size_t i = 0; i < kPhaserStages; ++i)
    {
        float f_l = constrain(freq_l * static_cast<float>(i + 1), 20.0f, SAMPLE_RATE / 3.0f);
        float f_r = constrain(freq_r * static_cast<float>(i + 1), 20.0f, SAMPLE_RATE / 3.0f);
        phaser_left_[i].SetFrequency(f_l, SAMPLE_RATE);
        phaser_right_[i].SetFrequency(f_r, SAMPLE_RATE);
    }
}

FASTCODE void AppFxWitch::ModePhaser()
{
    float left  = q15_to_float(input_left_)  + phaser_fb_left_  * phaser_feedback_;
    float right = q15_to_float(input_right_) + phaser_fb_right_ * phaser_feedback_;

    float in_left  = left;
    float in_right = right;

    for (size_t i = 0; i < kPhaserStages; ++i)
    {
        left  = phaser_left_[i].Process(left);
        right = phaser_right_[i].Process(right);
    }

    phaser_fb_left_  = left;
    phaser_fb_right_ = right;

    // Mix in original (creates the classic phaser notch)
    output_left_  = float_to_q15((left + in_left)  * 0.5f);
    output_right_ = float_to_q15((right + in_right) * 0.5f);
}

// ── MODAL ─────────────────────────────────────────────────────────────────────

void AppFxWitch::ModeModalInit()
{
    for (size_t i = 0; i < kModalResonators; ++i)
    {
        resonator_svf_left_[i].SetType(Svf::Type::BANDPASS);
        resonator_svf_right_[i].SetType(Svf::Type::BANDPASS);
    }
}

void AppFxWitch::UpdateModalFrequencies(float fundamental, float resonance,
                                         float material_blend)
{
    // Interpolate between two adjacent material tables
    size_t mat_lo = static_cast<size_t>(material_blend);
    size_t mat_hi = constrain(mat_lo + 1, size_t{0}, size_t{3});
    float frac    = material_blend - static_cast<float>(mat_lo);

    for (size_t i = 0; i < kModalResonators; ++i)
    {
        float ratio = kModalPartials[mat_lo][i] * (1.0f - frac)
                    + kModalPartials[mat_hi][i] * frac;
        float f = fundamental * ratio;
        f = constrain(f, 20.0f, SAMPLE_RATE / 3.0f);

        resonator_svf_left_[i].SetFrequency(f);
        resonator_svf_left_[i].SetResonance(resonance);
        resonator_svf_right_[i].SetFrequency(f);
        resonator_svf_right_[i].SetResonance(resonance);
    }
}

FASTCODE void AppFxWitch::ModeModal()
{
    // Reuse resonator SVF arrays (same processing)
    q15_t wet_left  = Q15_ZERO;
    q15_t wet_right = Q15_ZERO;

    for (size_t i = 0; i < kModalResonators; ++i)
    {
        wet_left  = q15_add(wet_left,  resonator_svf_left_[i].Process(input_left_));
        wet_right = q15_add(wet_right, resonator_svf_right_[i].Process(input_right_));
    }
    output_left_  = wet_left  >> 2;
    output_right_ = wet_right >> 2;
}

// ─────────────────────────────────────────────────────────────────────────────
// Audio loop (core 0)
// ─────────────────────────────────────────────────────────────────────────────

FASTCODE void AppFxWitch::AudioLoop(q15_t *input, q15_t *output, size_t size)
{
    if (!inited_) return;

    for (auto &pot : pots_)
        pot->Process();
    mode_selector_.Process();

    if (Kastle2::base.GetClock().IsNowTrigger())
        clock_trigger_ = true;

    if (trigger_detect_.Process(Kastle2::hw.GetTriggerIn()))
        trigger_trigger_ = true;

    size_t elapsed_ticks = Kastle2::base.GetClock().GetCurrentTicks();
    if (elapsed_ticks == 6)
        time_sh_trigger_ = true;
    else if (elapsed_ticks == 23)
        mode_sh_trigger_ = true;

    input_buffer_  = input;
    output_buffer_ = output;
    buffer_size_   = size;

    MultiCore::SendMessage(MultiCore::MessageType::BEGIN);

    for (size_t i = 0; i < size; ++i)
    {
        input_left_  = input[2 * i];
        input_right_ = input[2 * i + 1];
        sample_being_processed_ = i;

        // Global feedback injection (all modes except delay-based ones)
        if (mode_ != Mode::STRINGER)
        {
            input_left_ = q15_add(
                q15_mult(q15_div(feedback_delay_left_->Read(),  27853), feedback_volume_),
                q15_mult(input_left_,  (Q15_MAX - feedback_volume_) / 2 + Q15_HALF));
            input_right_ = q15_add(
                q15_mult(q15_div(feedback_delay_right_->Read(), 27853), feedback_volume_),
                q15_mult(input_right_, (Q15_MAX - feedback_volume_) / 2 + Q15_HALF));
        }

        output_left_  = Q15_ZERO;
        output_right_ = Q15_ZERO;

        switch (mode_)
        {
        case Mode::RESONATOR: ModeResonator(); break;
        case Mode::STRINGER:  ModeStringer();  break;
        case Mode::REVERB:    ModeReverb();    break;
        case Mode::SHIMMER:   ModeShimmer();   break;
        case Mode::PINGER:    ModePinger();    break;
        case Mode::DISPERSER: ModeDisperser(); break;
        case Mode::PHASER:    ModePhaser();    break;
        case Mode::MODAL:     ModeModal();     break;
        default: break;
        }

        output[2 * i]     = output_left_;
        output[2 * i + 1] = output_right_;

        CheckDryWet();

        MultiCore::SendMessage(MultiCore::MessageType::SAMPLE_REQUEST, i);
    }

    if (trigger_blink_counter_ > 0)
        trigger_blink_counter_--;

    MultiCore::WaitForMessage(MultiCore::MessageType::DONE);
}

// ─────────────────────────────────────────────────────────────────────────────
// Second core (post-processing)
// ─────────────────────────────────────────────────────────────────────────────

FASTCODE void AppFxWitch::SecondCoreProcess(size_t index)
{
    q15_t left  = output_buffer_[2 * index];
    q15_t right = output_buffer_[2 * index + 1];

    left  = dj_filter_left_.Process(left);
    right = dj_filter_right_.Process(right);
    left  = q15_div(left,  Q15_HALF);
    right = q15_div(right, Q15_HALF);

    if (mode_ != Mode::STRINGER)
    {
        feedback_delay_left_->Write(
            feedback_filter_left_.Process(
                feedback_filter_lp_left_.Process(
                    feedback_clip_.Process(left))));
        feedback_delay_right_->Write(
            feedback_filter_right_.Process(
                feedback_filter_lp_right_.Process(
                    feedback_clip_.Process(right))));
    }

    output_buffer_[2 * index] = q15_add(
        q15_mult(input_buffer_[2 * index],     Q15_MAX - global_dry_wet_),
        q15_mult(left,                          global_dry_wet_));
    output_buffer_[2 * index + 1] = q15_add(
        q15_mult(input_buffer_[2 * index + 1], Q15_MAX - global_dry_wet_),
        q15_mult(right,                         global_dry_wet_));
}

FASTCODE void AppFxWitch::SecondCoreWorker()
{
    while (inited_)
    {
        if (MultiCore::HasMessage())
        {
            Kastle2::hw.SetDebugPin(1, 1);
            MultiCore::Message m = MultiCore::GetMessage();
            switch (m.type)
            {
            case MultiCore::MessageType::BEGIN:
                second_core_processed_samples_ = 0;
                break;
            case MultiCore::MessageType::SAMPLE_REQUEST:
                SecondCoreProcess(m.data);
                second_core_processed_samples_++;
                if (second_core_processed_samples_ == buffer_size_)
                    MultiCore::SendMessage(MultiCore::MessageType::DONE);
                break;
            default:
                break;
            }
            Kastle2::hw.SetDebugPin(1, 0);
        }
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// Dry-wet helpers
// ─────────────────────────────────────────────────────────────────────────────

void AppFxWitch::SetDryWet(q15_t dry_wet)
{
    if (q15_abs(global_dry_wet_queue_ - dry_wet) < 8) return;
    global_dry_wet_queue_      = dry_wet;
    dry_wet_change_counter_    = kDryWetChangeCounterMax;
}

void AppFxWitch::CheckDryWet()
{
    if (global_dry_wet_ != global_dry_wet_queue_ &&
        ((q15_abs(output_left_  - input_left_)  < kLowSignal &&
          q15_abs(output_right_ - input_right_) < kLowSignal) ||
         dry_wet_change_counter_ == 0))
    {
        global_dry_wet_ = global_dry_wet_queue_;
    }
    if (dry_wet_change_counter_ > 0)
        dry_wet_change_counter_--;
}

// ─────────────────────────────────────────────────────────────────────────────
// UI loop (main thread, ~916 Hz)
// ─────────────────────────────────────────────────────────────────────────────

void AppFxWitch::UiLoop()
{
    for (auto &pot : pots_)
        pot->ReadValue();
    mode_selector_.ReadValue();

    Kastle2::codec.SetZeroCrossUpdate(
        Kastle2::base.GetInputEnvelopeFollower().GetEnvelope() > q15(0.05f));

    // Dequeue flags
    bool clock_triggered    = clock_trigger_;  clock_trigger_    = false;
    bool time_sh_triggered  = time_sh_trigger_; time_sh_trigger_  = false;
    bool mode_sh_triggered  = mode_sh_trigger_; mode_sh_trigger_  = false;
    bool trigger_triggered  = trigger_trigger_; trigger_trigger_  = false;

    (void)clock_triggered; // may be used by future modes

    // CV mode handling
    cv_mode_ = Kastle2::hw.GetAnalogValue(CV_MODE);
    bool cv_mode_jumped = (diff(cv_mode_, cv_mode_prev_) > kModeCvJumped);
    cv_mode_prev_ = cv_mode_;

    if ((mode_sh_triggered && diff(cv_mode_, cv_mode_in_use_) > kModeCvChanged) || cv_mode_jumped)
    {
        mode_selector_.TriggerAdcRead();
        cv_mode_in_use_ = cv_mode_;
    }

    // Trigger event
    if (trigger_triggered)
        ModeTrigger();

    // Sample-and-hold stepped CV on clock
    if (time_sh_triggered)
        cv_step_ = Kastle2::hw.GetAnalogValue(CV_STEP);

    // Read pots
    int32_t feedback = pots_[Pot::FEEDBACK]->GetValue();
    feedback += apply_pot_mod_attenuvert(Kastle2::hw.GetAnalogValue(CV_FEEDBACK),
                                         pots_[Pot::FEEDBACK_MOD]->GetValue());
    feedback = constrain(feedback, POT_MIN, POT_MAX);

    int32_t filter = pots_[Pot::FILTER]->GetValue();
    int32_t stereo = pots_[Pot::STEREO]->GetValue();

    int32_t dry_wet = pots_[Pot::AMOUNT]->GetValue();
    dry_wet += apply_pot_mod_attenuvert(Kastle2::hw.GetAnalogValue(CV_DRYWET),
                                         pots_[Pot::AMOUNT_MOD]->GetValue());
    dry_wet = constrain(dry_wet, POT_MIN, POT_MAX);

    int32_t time = pots_[Pot::TIME]->GetValue();
    time += apply_pot_mod_attenuvert(Kastle2::hw.GetAnalogValue(CV_FREE),
                                      pots_[Pot::TIME_MOD]->GetValue());
    time += apply_pot_mod_attenuvert(cv_step_, pots_[Pot::TIME_MOD]->GetValue());
    time = constrain(time, POT_MIN, POT_MAX);

    // Mode change detection
    Mode new_mode = static_cast<Mode>(mode_selector_.GetMode());
    if (new_mode != mode_)
    {
        mode_prev_ = mode_;
        mode_      = new_mode;
        ModeInit();
    }

    // Per-mode parameter updates
    SetDryWet(curve_map(dry_wet, kMapGlobalDryWet));

    switch (mode_)
    {
    // ── RESONATOR ──────────────────────────────────────────────────────────
    case Mode::RESONATOR:
    {
        feedback_delay_  = 0;
        feedback_volume_ = Q15_ZERO;
        resonator_freq_     = curve_map(time,     kMapResonatorFreq);
        resonator_resonance_= curve_map(feedback, kMapResonatorResonance);
        resonator_spread_   = curve_map(filter,   kMapResonatorSpread);
        resonator_detune_   = curve_map(stereo,   kMapResonatorStereoDetune);
        UpdateResonatorFrequencies(resonator_freq_, resonator_spread_,
                                    resonator_resonance_, resonator_detune_);
        break;
    }

    // ── STRINGER ───────────────────────────────────────────────────────────
    case Mode::STRINGER:
    {
        feedback_delay_  = 0;
        feedback_volume_ = Q15_ZERO;
        stringer_len_left_ = curve_map(time, kMapStringerDelaySamples);
        float ratio = curve_map(stereo, kMapStringerStereoRatio);
        stringer_len_right_ = constrain(
            static_cast<size_t>(static_cast<float>(stringer_len_left_) * ratio),
            size_t{10}, size_t{2000});
        stringer_delay_left_->SetDelay(stringer_len_left_);
        stringer_delay_right_->SetDelay(stringer_len_right_);
        stringer_feedback_   = curve_map(feedback, kMapStringerLoopGain);
        stringer_brightness_ = q15_inv(curve_map(filter, kMapStringerBrightness));
        stringer_excitation_ = curve_map(dry_wet, kMapStringerExcitation);
        break;
    }

    // ── REVERB ─────────────────────────────────────────────────────────────
    case Mode::REVERB:
    {
        feedback_delay_  = 0;
        feedback_volume_ = Q15_ZERO;
        float room    = curve_map(time,     kMapReverbRoomSize);
        float damping = curve_map(feedback, kMapReverbDamping);
        reverb_feedback_ = float_to_q15(room);
        // damp1 = memory coeff (high → dark), damp2 = new-output coeff (high → bright)
        float d1 = damping * 0.9f;
        reverb_damp1_ = float_to_q15(d1);
        reverb_damp2_ = float_to_q15(1.0f - d1);
        // FILTER controls pre-filter tone via DJ filter crossfade
        {
            static constexpr auto kMapReverbFilter = MapDef<int32_t, 4>{
                {pot(0.0f), pot(0.49f), pot(0.51f), pot(1.0f)},
                {q15(-0.7f), q15(0.0f), q15(0.0f), q15(0.7f)}};
            dj_filter_left_.SetCrossfade(curve_map(filter, kMapReverbFilter));
            dj_filter_right_.SetCrossfade(curve_map(filter, kMapReverbFilter));
        }
        break;
    }

    // ── SHIMMER ────────────────────────────────────────────────────────────
    case Mode::SHIMMER:
    {
        feedback_delay_  = 0;
        feedback_volume_ = Q15_ZERO;
        float room    = curve_map(time,     kMapReverbRoomSize);
        // FILTER → reverb damping; FEEDBACK → shimmer mix
        float damping = curve_map(filter,   kMapReverbDamping);
        reverb_feedback_ = float_to_q15(room);
        float d1 = damping * 0.9f;
        reverb_damp1_ = float_to_q15(d1);
        reverb_damp2_ = float_to_q15(1.0f - d1);
        shimmer_mix_  = curve_map(feedback, kMapShimmerMix);
        dj_filter_left_.SetCrossfade(0);
        dj_filter_right_.SetCrossfade(0);
        break;
    }

    // ── PINGER ─────────────────────────────────────────────────────────────
    case Mode::PINGER:
    {
        feedback_delay_  = 0;
        feedback_volume_ = Q15_ZERO;
        float pinger_freq = curve_map(time, kMapPingerFreq);
        float pinger_res  = curve_map(feedback, kMapPingerResonance);
        float stereo_r    = curve_map(stereo, kMapPingerStereoRatio);
        pinger_svf_left_.SetFrequency(pinger_freq);
        pinger_svf_left_.SetResonance(pinger_res);
        pinger_svf_right_.SetFrequency(pinger_freq * stereo_r);
        pinger_svf_right_.SetResonance(pinger_res);
        // Decay time controlled by filter pot
        float decay_t = curve_map(filter, kMapResonatorResonance) * 2.0f + 0.05f;
        pinger_env_left_.SetDecayTime(decay_t);
        pinger_env_right_.SetDecayTime(decay_t);
        break;
    }

    // ── DISPERSER ──────────────────────────────────────────────────────────
    case Mode::DISPERSER:
    {
        feedback_delay_  = 0;
        feedback_volume_ = Q15_ZERO;
        float center = curve_map(time,     kMapDisperserCenter);
        float spread = curve_map(filter,   kMapDisperserSpread);
        disperser_feedback_ = curve_map(feedback, kMapDisperserFeedback);
        UpdateDisperserCoeffs(center, spread);
        break;
    }

    // ── PHASER ─────────────────────────────────────────────────────────────
    case Mode::PHASER:
    {
        feedback_delay_  = 0;
        feedback_volume_ = Q15_ZERO;
        phaser_rate_     = curve_map(time,     kMapPhaserRate);
        phaser_feedback_ = curve_map(feedback, kMapPhaserFeedback);
        phaser_depth_    = curve_map(filter,   kMapPhaserDepth);
        float stereo_phase = curve_map(stereo, kMapPhaserStereoPhase);

        // Advance LFO phases
        phaser_lfo_phase_left_  += phaser_rate_ / AUDIO_LOOP_RATE;
        phaser_lfo_phase_right_  = phaser_lfo_phase_left_ + stereo_phase;
        if (phaser_lfo_phase_left_  >= 1.0f) phaser_lfo_phase_left_  -= 1.0f;
        if (phaser_lfo_phase_right_ >= 1.0f) phaser_lfo_phase_right_ -= 1.0f;

        UpdatePhaserCoeffs(phaser_lfo_phase_left_, phaser_lfo_phase_right_,
                           phaser_depth_, kPhaserBaseFreq);
        break;
    }

    // ── MODAL ──────────────────────────────────────────────────────────────
    case Mode::MODAL:
    {
        feedback_delay_  = 0;
        feedback_volume_ = Q15_ZERO;
        modal_freq_      = curve_map(time,     kMapModalFreq);
        modal_resonance_ = curve_map(feedback, kMapModalResonance);
        modal_material_  = curve_map(filter,   kMapModalMaterial);
        UpdateModalFrequencies(modal_freq_, modal_resonance_, modal_material_);
        break;
    }

    default:
        break;
    }

    // LED: blink on trigger
    uint32_t mode_color = kLedColors[mode_];
    uint32_t led1_color = (trigger_blink_counter_ > 0) ? WS2812::WHITE : mode_color;
    Kastle2::hw.SetLed(Hardware::Led::LED_1, led1_color);
    Kastle2::hw.SetLed(Hardware::Led::LED_2, mode_color);
    Kastle2::hw.SetLed(Hardware::Led::LED_3, mode_color);
}

// ─────────────────────────────────────────────────────────────────────────────
// MIDI callback
// ─────────────────────────────────────────────────────────────────────────────

void AppFxWitch::MidiCallback(midi::Message *msg)
{
    for (auto &pot : pots_)
        pot->MidiCallback(msg);
    mode_selector_.MidiCallback(msg);
}
