/*
MIT License
Copyright (c) 2025 Bastl Instruments

FX Witch – spectral & physical-modelling effects for Kastle 2.
App ID: 0xB2
*/

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <array>

#include "common/controls/FancyMode.hpp"
#include "common/controls/FancyPot.hpp"
#include "common/core/App.hpp"
#include "common/core/Hardware.hpp"
#include "common/core/Memory.hpp"
#include "common/dsp/control/AdsrEnv.hpp"
#include "common/dsp/control/EnvelopeFollower.hpp"
#include "common/dsp/effects/SoftClipper.hpp"
#include "common/dsp/filters/DjFilter.hpp"
#include "common/dsp/filters/Svf.hpp"
#include "common/dsp/math/qmath.hpp"
#include "common/dsp/synthesis/Oscillator.hpp"
#include "common/dsp/utility/AdvancedDynamicDelayLine.hpp"
#include "common/dsp/utility/EdgeDetector.hpp"
#include "common/fastcode.hpp"
#include "common/peripherals/WS2812.hpp"
#include "FxWitchParameterMaps.hpp"
#include "cc.hpp"

namespace kastle2
{

class AppFxWitch : public virtual App
{
public:
    enum class Mode
    {
        RESONATOR,  // TEAL        – spectral harmonic resonator
        STRINGER,   // AQUAMARINE  – Karplus-Strong physical model
        REVERB,     // BLUE        – algorithmic (Freeverb) reverb
        SHIMMER,    // INDIGO      – shimmer reverb
        PINGER,     // LIGHT_GREEN – resonant filter ping
        DISPERSER,  // ORANGE      – all-pass disperser chain
        PHASER,     // LIGHT_PINK  – multi-stage phaser
        MODAL,      // CORAL       – modal resonance
        COUNT,
    };

    static inline const EnumArray<Mode, uint32_t> kLedColors = {
        WS2812::TEAL,
        WS2812::AQUAMARINE,
        WS2812::BLUE,
        WS2812::INDIGO,
        WS2812::LIGHT_GREEN,
        WS2812::ORANGE,
        WS2812::LIGHT_PINK,
        WS2812::CORAL,
    };

    void Init();
    void DeInit();

    FASTCODE void AudioLoop(q15_t *input, q15_t *output, size_t size);
    void UiLoop();
    FASTCODE void SecondCoreWorker();
    void MemoryInitialization() {}
    void MidiCallback(midi::Message *msg);

    uint8_t GetId() { return 0xB2; }

private:
    // ── CV / pot inputs ──────────────────────────────────────────────────────
    static constexpr Hardware::AnalogInput CV_FREE     = Hardware::AnalogInput::PITCH_1;
    static constexpr Hardware::AnalogInput CV_STEP     = Hardware::AnalogInput::PITCH_2;
    static constexpr Hardware::AnalogInput CV_DRYWET   = Hardware::AnalogInput::PARAM_3;
    static constexpr Hardware::AnalogInput CV_FEEDBACK = Hardware::AnalogInput::PARAM_1;
    static constexpr Hardware::AnalogInput CV_MODE     = Hardware::AnalogInput::MODE;

    static constexpr size_t kMemMode = Memory::ADDR_APP_SPACE + 0x0;
    static constexpr size_t kMidiMinNote = 48;
    static constexpr size_t kModeShortPressUnder = s2alr(1.5f);

    // ── Mode selector ─────────────────────────────────────────────────────────
    FancyMode mode_selector_ = FancyMode(FancyMode::Config{
        .memory_addr           = kMemMode,
        .modes_count           = static_cast<size_t>(Mode::COUNT),
        .midi_cc               = cc::MODE,
        .midi_attenuator_cc    = cc::MODE_MOD,
        .midi_output_cc        = cc::OUT_MODE,
        .midi_note_control     = FancyPot::MidiNoteControl{
            .start  = 0,
            .repeat = 12,
            .end    = kMidiMinNote},
    });
    Mode mode_      = Mode::RESONATOR;
    Mode mode_prev_ = Mode::RESONATOR;

    // ── Pots ─────────────────────────────────────────────────────────────────
    enum class Pot
    {
        FEEDBACK,
        FEEDBACK_MOD,
        AMOUNT,
        AMOUNT_MOD,
        STEREO,
        TIME,
        TIME_MOD,
        FILTER,
        MODE_MOD,
        COUNT
    };
    EnumArray<Pot, std::unique_ptr<FancyPot>> pots_;

    // ── Common audio state ───────────────────────────────────────────────────
    bool inited_ = false;

    q15_t input_left_  = Q15_ZERO;
    q15_t input_right_ = Q15_ZERO;
    q15_t output_left_ = Q15_ZERO;
    q15_t output_right_ = Q15_ZERO;

    // Global dry/wet (written by UiLoop, read in second core)
    q15_t global_dry_wet_       = Q15_ZERO;
    q15_t global_dry_wet_queue_ = Q15_ZERO;
    size_t dry_wet_change_counter_ = 0;
    static constexpr size_t kDryWetChangeCounterMax = 200;
    static constexpr q15_t  kLowSignal = 3277; // ≈0.1

    // Feedback path (shared across all modes that use global feedback)
    std::unique_ptr<AdvancedDynamicDelayLine<q15least_t>> feedback_delay_left_;
    std::unique_ptr<AdvancedDynamicDelayLine<q15least_t>> feedback_delay_right_;
    SoftClipper  feedback_clip_;
    Svf          feedback_filter_left_;
    Svf          feedback_filter_right_;
    Svf          feedback_filter_lp_left_;
    Svf          feedback_filter_lp_right_;
    q15_t        feedback_volume_ = Q15_ZERO;
    size_t       feedback_delay_  = 0;

    // DJ filter (second-core post-processing)
    DjFilter dj_filter_left_;
    DjFilter dj_filter_right_;

    // Trigger / clock flags
    EdgeDetector trigger_detect_  = EdgeDetector(EdgeDetector::Type::RISING);
    bool trigger_trigger_  = false;
    bool clock_trigger_    = false;
    bool time_sh_trigger_  = false;
    bool mode_sh_trigger_  = false;
    int32_t cv_step_ = 0;
    size_t trigger_blink_counter_ = 0;

    // CV mode state
    int32_t cv_mode_       = 0;
    int32_t cv_mode_prev_  = 0;
    int32_t cv_mode_in_use_ = 0;
    static constexpr int32_t kModeCvChanged = ADC_5V / 100;
    static constexpr int32_t kModeCvJumped  = ADC_3V;

    // Second-core handshake
    size_t  second_core_processed_samples_ = 0;
    size_t  buffer_size_   = 0;
    size_t  sample_being_processed_ = 0;
    q15_t  *input_buffer_  = nullptr;
    q15_t  *output_buffer_ = nullptr;

    // LFOs (phaser, shimmer)
    Oscillator lfo_left_;
    Oscillator lfo_right_;

    // ── Inner DSP helper structs ──────────────────────────────────────────────

    // Feedback comb filter used by REVERB and SHIMMER
    struct CombFilter
    {
        std::unique_ptr<q15least_t[]> buf;
        size_t size = 0;
        size_t ptr  = 0;
        q15_t  filter_store = Q15_ZERO;

        void Init(size_t n)
        {
            buf         = std::make_unique<q15least_t[]>(n);
            size        = n;
            ptr         = 0;
            filter_store = Q15_ZERO;
            for (size_t i = 0; i < n; ++i) buf[i] = 0;
        }

        FASTCODE q15_t Process(q15_t input, q15_t feedback, q15_t damp1, q15_t damp2)
        {
            q15_t out = buf[ptr];
            filter_store = q15_add(q15_mult(out, damp2), q15_mult(filter_store, damp1));
            buf[ptr]     = q15_saturate(q15_add(input, q15_mult(filter_store, feedback)));
            if (++ptr >= size) ptr = 0;
            return out;
        }
    };

    // All-pass filter used by REVERB and SHIMMER
    struct AllPassFilter
    {
        std::unique_ptr<q15least_t[]> buf;
        size_t size = 0;
        size_t ptr  = 0;
        static constexpr q15_t kFeedback = q15(0.5f);

        void Init(size_t n)
        {
            buf  = std::make_unique<q15least_t[]>(n);
            size = n;
            ptr  = 0;
            for (size_t i = 0; i < n; ++i) buf[i] = 0;
        }

        FASTCODE q15_t Process(q15_t input)
        {
            q15_t buf_out  = buf[ptr];
            buf[ptr]       = q15_saturate(q15_add(input, q15_mult(buf_out, kFeedback)));
            if (++ptr >= size) ptr = 0;
            return q15_sub(buf_out, q15_mult(input, kFeedback));
        }
    };

    // First-order all-pass section (float, used by DISPERSER and PHASER)
    struct AllPassSection
    {
        float x1 = 0.0f;
        float y1 = 0.0f;
        float c  = 0.0f;

        float Process(float x)
        {
            float y = -c * x + x1 + c * y1;
            x1 = x;
            y1 = y;
            return y;
        }

        void SetFrequency(float freq, float sr)
        {
            float t = tanf(3.14159265f * freq / sr);
            c = (t - 1.0f) / (t + 1.0f);
        }

        void Reset() { x1 = 0.0f; y1 = 0.0f; }
    };

    // ── Mode-specific state ───────────────────────────────────────────────────

    // RESONATOR and MODAL share these SVF arrays (modes are exclusive)
    Svf resonator_svf_left_[kModalResonators];
    Svf resonator_svf_right_[kModalResonators];

    // RESONATOR
    float   resonator_freq_     = 200.0f;
    float   resonator_spread_   = 1.0f;
    float   resonator_resonance_ = 0.5f;
    float   resonator_detune_   = 0.0f;

    // STRINGER
    std::unique_ptr<AdvancedDynamicDelayLine<q15least_t>> stringer_delay_left_;
    std::unique_ptr<AdvancedDynamicDelayLine<q15least_t>> stringer_delay_right_;
    q15_t  stringer_feedback_   = Q15_ZERO;
    q15_t  stringer_brightness_ = Q15_ZERO;
    q15_t  stringer_excitation_ = Q15_ZERO;
    q15_t  stringer_last_left_  = Q15_ZERO;
    q15_t  stringer_last_right_ = Q15_ZERO;
    size_t stringer_len_left_   = 200;
    size_t stringer_len_right_  = 200;

    // REVERB and SHIMMER share these buffers
    CombFilter    reverb_comb_left_[4];
    CombFilter    reverb_comb_right_[4];
    AllPassFilter reverb_ap_left_[2];
    AllPassFilter reverb_ap_right_[2];
    q15_t  reverb_feedback_  = Q15_ZERO;
    q15_t  reverb_damp1_     = Q15_MAX;
    q15_t  reverb_damp2_     = Q15_ZERO;

    // SHIMMER extra state (pitch-shift buffer + modulated read)
    std::unique_ptr<q15least_t[]> shimmer_buf_left_;
    std::unique_ptr<q15least_t[]> shimmer_buf_right_;
    size_t shimmer_write_left_  = 0;
    size_t shimmer_write_right_ = 0;
    float  shimmer_read_left_   = 0.0f;
    float  shimmer_read_right_  = 0.0f;
    float  shimmer_rate_        = 0.5f;
    float  shimmer_mix_         = 0.0f;

    // PINGER
    Svf           pinger_svf_left_;
    Svf           pinger_svf_right_;
    AdsrEnv       pinger_env_left_;
    AdsrEnv       pinger_env_right_;
    EnvelopeFollower pinger_follower_left_;
    EnvelopeFollower pinger_follower_right_;
    bool   pinger_triggered_ = false;
    bool   pinger_prev_env_above_ = false;

    // DISPERSER
    AllPassSection disperser_left_[kDisperserStages];
    AllPassSection disperser_right_[kDisperserStages];
    float  disperser_feedback_ = 0.0f;
    float  disperser_fb_left_  = 0.0f;
    float  disperser_fb_right_ = 0.0f;

    // PHASER
    AllPassSection phaser_left_[kPhaserStages];
    AllPassSection phaser_right_[kPhaserStages];
    float  phaser_feedback_ = 0.0f;
    float  phaser_fb_left_  = 0.0f;
    float  phaser_fb_right_ = 0.0f;
    float  phaser_lfo_phase_left_  = 0.0f;
    float  phaser_lfo_phase_right_ = 0.0f;
    float  phaser_rate_     = 0.5f;
    float  phaser_depth_    = 1000.0f;
    float  phaser_base_     = kPhaserBaseFreq;

    // MODAL (reuses resonator SVF arrays)
    float  modal_freq_      = 200.0f;
    float  modal_resonance_ = 0.7f;
    float  modal_material_  = 0.0f; // 0–3

    // ── Private methods ───────────────────────────────────────────────────────
    void ModeInit();
    void ModeTrigger();

    void ModeResonatorInit();
    void ModeResonator();

    void ModeStringerInit();
    void ModeStringer();

    void ModeReverbInit();
    void ModeReverb();

    void ModeShimmerInit();
    void ModeShimmer();

    void ModePingerInit();
    void ModePinger();

    void ModeDisperserInit();
    void ModeDisperser();

    void ModePhaserInit();
    void ModePhaser();

    void ModeModalInit();
    void ModeModal();

    void SecondCoreProcess(size_t index);
    void SetDryWet(q15_t dry_wet);
    void CheckDryWet();

    // Interpolate between two modal partial tables based on fractional blend t (0–1)
    void UpdateModalFrequencies(float fundamental, float resonance, float material_blend);
    // Update resonator SVF frequencies for RESONATOR mode
    void UpdateResonatorFrequencies(float fundamental, float spread, float resonance, float detune);
    // Recompute all disperser/phaser allpass coefficients
    void UpdateDisperserCoeffs(float center_freq, float spread_octaves);
    void UpdatePhaserCoeffs(float lfo_phase_left, float lfo_phase_right,
                            float depth, float base_freq);
};

} // namespace kastle2
