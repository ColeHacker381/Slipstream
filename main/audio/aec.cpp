
#include "aec.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

#include "dsp/resampler.hpp"

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"

namespace {

constexpr char TAG[] = "slipstream_aec";

// ============================================================
// User configuration
// ============================================================

constexpr bool ENABLE_AEC = true;

// When true, benchmark the canceller without
// replacing the microphone output.

constexpr bool FORCE_BYPASS = false;

// Additional delay relative to the previous
// submitted speaker block.
//
// Change after inspecting AEC DELAY logs.

constexpr uint32_t REFERENCE_DELAY_MS = 65;

// Enable periodic reference delay estimation.

constexpr bool ENABLE_DELAY_DIAGNOSTICS = true;

// ============================================================
// Audio configuration
// ============================================================

constexpr uint32_t SAMPLE_RATE = 16000;

constexpr uint32_t BLOCK_SAMPLES = 160;

constexpr uint32_t HW_FRAMES = 480;

// ============================================================
// Adaptive filter configuration
// ============================================================

constexpr uint32_t ADAPT_INTERVAL = 4;

constexpr uint32_t FILTER_TAPS = 128;

// Normalized LMS adaptation rate.

constexpr float ADAPT_RATE = 0.15f;

// Reduced adaptation during probable double-talk.

constexpr float DOUBLE_TALK_RATE = 0.005f;

// PCM is normalized to approximately [-1, 1].

constexpr float PCM_SCALE =
    1.0f / 32768.0f;

// Regularization prevents unstable updates
// when reference energy approaches zero.

constexpr float EPSILON = 0.0001f;

// Minimum reference RMS before adapting.

constexpr float MIN_REFERENCE_RMS =
    0.002f;

// Numerical safety limits.

constexpr float MAX_COEFFICIENT = 2.0f;

constexpr float MAX_UPDATE = 0.025f;

// Double-talk detection parameters.

constexpr float DOUBLE_TALK_RATIO = 4.0f;

constexpr float DOUBLE_TALK_COHERENCE = 0.35f;

constexpr uint32_t DOUBLE_TALK_HOLD = 8;

// Time allowed for initial adaptation before
// enabling stricter double-talk protection.

constexpr uint32_t TRAINING_BLOCKS = 100;

// ============================================================
// Reference history
// ============================================================

constexpr uint32_t REF_RING_SIZE = 2048;

constexpr uint32_t REF_RING_MASK =
    REF_RING_SIZE - 1;

constexpr uint32_t REFERENCE_DELAY =
    REFERENCE_DELAY_MS *
    SAMPLE_RATE / 1000;

constexpr uint32_t MAX_DELAY_SEARCH = 1600;

// Delay search resolutions:
//
// 16 samples = 1 ms.

constexpr uint32_t DELAY_STEP = 16;

constexpr uint32_t DELAY_CANDIDATES =
    MAX_DELAY_SEARCH / DELAY_STEP + 1;

// Run a correlation scan every 100 ms.

constexpr uint32_t DELAY_SCAN_INTERVAL = 25;

// Accumulate multiple observations before
// reporting the strongest candidate.

constexpr uint32_t DELAY_SCAN_COUNT = 10;

static_assert(
    (REF_RING_SIZE & REF_RING_MASK) == 0
);

static_assert(
    FILTER_TAPS > 0
);

static_assert(
    REFERENCE_DELAY +
    BLOCK_SAMPLES +
    FILTER_TAPS <= REF_RING_SIZE
);

static_assert(
    MAX_DELAY_SEARCH +
    BLOCK_SAMPLES <= REF_RING_SIZE
);

// ============================================================
// State
// ============================================================

bool ready = false;

bool initialization_attempted = false;

// Independent speaker reference resampler.
//
// Do not share its filter history with the
// microphone or RF playback resampler.

dsp::VoiceResampler reference_resampler;

int16_t reference_48k[HW_FRAMES] = {};

int16_t reference_16k[BLOCK_SAMPLES] = {};

int16_t reference_ring[REF_RING_SIZE] = {};

uint32_t reference_write = 0;

uint32_t reference_valid = 0;

uint32_t reference_generation = 0;

uint32_t last_processed_generation = 0;

// ============================================================
// Adaptive filter storage
// ============================================================
//
// The reference history is mirrored so a
// complete FIR window is always contiguous.
//
// This eliminates modulo operations from
// the expensive dot-product loops.
//

alignas(16) float weights[FILTER_TAPS] = {};

alignas(16) float history[
    FILTER_TAPS * 2
] = {};

uint32_t history_position = 0;

float rolling_energy = 0.0f;

// ============================================================
// Adaptation control
// ============================================================

uint32_t trained_blocks = 0;

uint32_t double_talk_hold = 0;

uint32_t stream_gap_count = 0;

// Smooth statistics from the previous block.

float previous_mic_power = 0.0f;

float previous_echo_power = 0.0f;

float previous_cross_power = 0.0f;

float previous_ref_power = 0.0f;

// ============================================================
// Delay estimator
// ============================================================

float delay_scores[DELAY_CANDIDATES] = {};

uint32_t delay_observations[
    DELAY_CANDIDATES
] = {};

uint32_t delay_scan_counter = 0;

uint32_t delay_scan_count = 0;

uint32_t reported_delay = 0;

float reported_correlation = 0.0f;

float configured_correlation = 0.0f;

// ============================================================
// Diagnostics
// ============================================================

struct Metrics {

    uint32_t reference_blocks = 0;

    uint32_t microphone_blocks = 0;

    uint32_t processed_blocks = 0;

    uint32_t missing_reference = 0;

    uint32_t stream_gaps = 0;

    uint32_t adapted_samples = 0;

    uint32_t double_talk_blocks = 0;

    uint32_t quiet_reference_blocks = 0;

    uint32_t safety_clamps = 0;

    uint32_t filter_resets = 0;

    uint32_t processing_max_us = 0;

    uint64_t processing_total_us = 0;

    uint32_t reference_max_us = 0;

    uint32_t correlation_max_us = 0;

    uint32_t correlation_scans = 0;

    uint32_t microphone_peak = 0;

    uint32_t output_peak = 0;

    double microphone_energy = 0.0;

    double reference_energy = 0.0;

    double output_energy = 0.0;

    double estimated_echo_energy = 0.0;

    double far_microphone_energy = 0.0;

    double far_output_energy = 0.0;

    uint32_t energy_samples = 0;

    uint32_t far_samples = 0;
};

Metrics metrics = {};

int64_t last_report_us = 0;

// ============================================================
// Helpers
// ============================================================

uint32_t magnitude(int16_t sample)
{
    const int32_t value = sample;

    return static_cast<uint32_t>(

        value < 0

        ? -value

        : value
    );
}

float normalized_sample(int16_t sample)
{
    return static_cast<float>(
        sample
    ) * PCM_SCALE;
}

int16_t to_pcm16(float sample)
{
    if (!std::isfinite(sample)) {

        ++metrics.safety_clamps;

        return 0;
    }

    float scaled =
        sample * 32768.0f;

    if (
        scaled > 32767.0f ||
        scaled < -32768.0f
    ) {

        ++metrics.safety_clamps;
    }

    scaled = std::clamp<float>(

        scaled,

        -32768.0f,

        32767.0f
    );

    return static_cast<int16_t>(
        scaled
    );
}

void reset_filter_history()
{
    std::memset(

        history,

        0,

        sizeof(history)
    );

    history_position = 0;

    rolling_energy = 0.0f;

    previous_mic_power = 0.0f;

    previous_echo_power = 0.0f;

    previous_cross_power = 0.0f;

    previous_ref_power = 0.0f;

    double_talk_hold = 0;
}

void reset_adaptive_filter()
{
    std::memset(

        weights,

        0,

        sizeof(weights)
    );

    reset_filter_history();

    trained_blocks = 0;

    ++metrics.filter_resets;
}

// ============================================================
// Reference history access
// ============================================================

bool have_reference(
    uint32_t delay
) {
    return reference_valid >=

        delay + BLOCK_SAMPLES;
}

int16_t reference_sample(
    uint32_t delay,

    uint32_t index
) {
    if (!have_reference(delay)) {

        return 0;
    }

    const uint32_t position =

        reference_write -

        BLOCK_SAMPLES -

        delay +

        index;

    return reference_ring[

        position & REF_RING_MASK
    ];
}

// ============================================================
// Delay estimation
// ============================================================
//
// Compare several delayed versions of the
// speaker reference against the microphone.
//
// Every candidate uses the same microphone
// block, allowing fairer comparisons.
//
// Scores are accumulated across multiple
// observations.
//
// The measured delay is diagnostic only.
// We do not automatically move the adaptive
// filter while a conversation is active.
//

void estimate_delay(
    const int16_t *microphone
) {
    if (!ENABLE_DELAY_DIAGNOSTICS) {

        return;
    }

    ++delay_scan_counter;

    if (
        delay_scan_counter <
        DELAY_SCAN_INTERVAL
    ) {

        return;
    }

    delay_scan_counter = 0;

    if (
        !have_reference(
            MAX_DELAY_SEARCH
        )
    ) {

        return;
    }

    const int64_t start =
        esp_timer_get_time();

    // Use every fourth sample for the
    // inexpensive coarse delay search.

    constexpr uint32_t STRIDE = 4;

    constexpr uint32_t COUNT =
        BLOCK_SAMPLES / STRIDE;

    float mic_sum = 0.0f;

    float mic_square_sum = 0.0f;

    for (
        uint32_t i = 0;

        i < BLOCK_SAMPLES;

        i += STRIDE
    ) {

        const float mic =

            normalized_sample(
                microphone[i]
            );

        mic_sum += mic;

        mic_square_sum +=
            mic * mic;
    }

    const float mic_power =

        mic_square_sum -

        mic_sum * mic_sum /
        static_cast<float>(COUNT);

    // Ignore quiet microphone blocks.

    if (mic_power < 0.00001f) {

        return;
    }

    // ========================================================
    // Measure every candidate against this
    // same captured microphone block.
    // ========================================================

    for (
        uint32_t candidate = 0;

        candidate < DELAY_CANDIDATES;

        ++candidate
    ) {

        const uint32_t delay =

            candidate * DELAY_STEP;

        const uint32_t base =

            reference_write -

            BLOCK_SAMPLES -

            delay;

        float cross = 0.0f;

        float ref_sum = 0.0f;

        float ref_square_sum = 0.0f;

        for (
            uint32_t i = 0;

            i < BLOCK_SAMPLES;

            i += STRIDE
        ) {

            const float mic =

                normalized_sample(
                    microphone[i]
                );

            const float ref =

                normalized_sample(

                    reference_ring[

                        (base + i) &

                        REF_RING_MASK
                    ]
                );

            cross +=
                mic * ref;

            ref_sum += ref;

            ref_square_sum +=
                ref * ref;
        }

        // Remove DC bias.

        cross -=

            mic_sum * ref_sum /

            static_cast<float>(COUNT);

        const float ref_power =

            ref_square_sum -

            ref_sum * ref_sum /

            static_cast<float>(COUNT);

        if (ref_power < 0.00001f) {

            continue;
        }

        const float denominator =

            std::sqrt(

                mic_power *

                ref_power
            );

        const float correlation =

            std::clamp<float>(

                std::fabs(

                    cross /

                    denominator
                ),

                0.0f,

                1.0f
            );

        delay_scores[candidate] +=

            correlation;

        ++delay_observations[
            candidate
        ];
    }

    ++delay_scan_count;

    ++metrics.correlation_scans;

    // ========================================================
    // Report strongest persistent candidate.
    // ========================================================

    if (
        delay_scan_count >=
        DELAY_SCAN_COUNT
    ) {

        float best_score = 0.0f;

        uint32_t best_candidate = 0;

        bool found = false;

        configured_correlation = 0.0f;

        for (
            uint32_t candidate = 0;

            candidate < DELAY_CANDIDATES;

            ++candidate
        ) {

            const uint32_t observations =

                delay_observations[
                    candidate
                ];

            // Require several observations
            // rather than trusting one block.

            if (
                observations <
                DELAY_SCAN_COUNT / 2
            ) {

                continue;
            }

            const float score =

                delay_scores[candidate] /

                static_cast<float>(
                    observations
                );

            if (

                candidate ==

                REFERENCE_DELAY /
                DELAY_STEP

            ) {

                configured_correlation =
                    score;
            }

            if (
                !found ||
                score > best_score
            ) {

                best_score = score;

                best_candidate =
                    candidate;

                found = true;
            }
        }

        reported_delay =

            found

            ? best_candidate *
              DELAY_STEP

            : 0;

        reported_correlation =

            found

            ? best_score

            : 0.0f;

        std::memset(

            delay_scores,

            0,

            sizeof(delay_scores)
        );

        std::memset(

            delay_observations,

            0,

            sizeof(delay_observations)
        );

        delay_scan_count = 0;
    }

    const uint32_t elapsed =

        static_cast<uint32_t>(

            esp_timer_get_time() -

            start
        );

    metrics.correlation_max_us =

        std::max<uint32_t>(

            metrics.correlation_max_us,

            elapsed
        );
}

// ============================================================
// Push one reference sample into the
// mirrored adaptive history.
// ============================================================

const float *push_history(float sample)
{
    // Move backwards so the newest
    // sample is the first FIR tap.

    history_position =

        history_position == 0

        ? FILTER_TAPS - 1

        : history_position - 1;

    const float previous =

        history[history_position];

    rolling_energy +=

        sample * sample -

        previous * previous;

    // Compensate for floating-point
    // roundoff over long runs.

    if (rolling_energy < 0.0f) {

        rolling_energy = 0.0f;
    }

    history[history_position] =

        sample;

    history[

        history_position +

        FILTER_TAPS

    ] = sample;

    return &history[history_position];
}

void refresh_history_energy()
{
    float power = 0.0f;

    for (
        uint32_t i = 0;

        i < FILTER_TAPS;

        ++i
    ) {

        power +=
            history[i] *
            history[i];
    }

    rolling_energy = power;
}

// ============================================================
// Adaptive FIR dot product
// ============================================================

inline float estimate_echo(
    const float *input
) {
    // Loop unrolling reduces dependency
    // chains and loop overhead.

    float sum0 = 0.0f;

    float sum1 = 0.0f;

    float sum2 = 0.0f;

    float sum3 = 0.0f;

    uint32_t i = 0;

    for (
        ;

        i + 3 < FILTER_TAPS;

        i += 4
    ) {

        sum0 +=

            weights[i] *

            input[i];

        sum1 +=

            weights[i + 1] *

            input[i + 1];

        sum2 +=

            weights[i + 2] *

            input[i + 2];

        sum3 +=

            weights[i + 3] *

            input[i + 3];
    }

    float sum =

        sum0 + sum1 +

        sum2 + sum3;

    for (
        ;

        i < FILTER_TAPS;

        ++i
    ) {

        sum +=

            weights[i] *

            input[i];
    }

    return sum;
}

// ============================================================
// NLMS coefficient update
// ============================================================

inline void update_weights(
    const float *input,

    float error,

    float adaptation_rate
) {
    // Normalize adaptation against the
    // complete reference window energy.

    const float factor =

        std::clamp<float>(

            adaptation_rate *

            error /

            (rolling_energy + EPSILON),

            -MAX_UPDATE,

            MAX_UPDATE
        );

    for (
        uint32_t i = 0;

        i < FILTER_TAPS;

        ++i
    ) {

        weights[i] +=

            factor *

            input[i];
    }
}

// ============================================================
// Double-talk protection
// ============================================================
//
// Avoid aggressively changing the acoustic
// model when the local person is speaking.
//
// This is intentionally conservative.
//
// Double-talk detection is not equivalent
// to muting the microphone. Echo subtraction
// continues while adaptation slows down.
//

bool detect_double_talk()
{
    if (
        trained_blocks <
        TRAINING_BLOCKS
    ) {

        return false;
    }

    constexpr float FLOOR =
        0.0000001f;

    if (
        previous_ref_power <
        MIN_REFERENCE_RMS *
        MIN_REFERENCE_RMS
    ) {

        return false;
    }

    const float denominator =

        std::sqrt(

            std::max<float>(

                previous_mic_power *

                previous_echo_power,

                FLOOR * FLOOR
            )
        );

    const float coherence =

        std::clamp<float>(

            std::fabs(

                previous_cross_power /

                denominator
            ),

            0.0f,

            1.0f
        );

    // Near-end speech typically increases
    // microphone power without producing
    // a corresponding increase in the
    // estimated echo.

    const bool excessive_mic_power =

        previous_mic_power >

        DOUBLE_TALK_RATIO *

        std::max<float>(

            previous_echo_power,

            FLOOR
        );

    const bool weak_echo_match =

        coherence <

        DOUBLE_TALK_COHERENCE;

    return

        excessive_mic_power &&

        weak_echo_match;
}

// ============================================================
// Periodic numerical protection
// ============================================================

void validate_weights()
{
    for (
        uint32_t i = 0;

        i < FILTER_TAPS;

        ++i
    ) {

        if (!std::isfinite(weights[i])) {

            reset_adaptive_filter();

            return;
        }

        weights[i] =

            std::clamp<float>(

                weights[i],

                -MAX_COEFFICIENT,

                MAX_COEFFICIENT
            );
    }
}

// ============================================================
// Diagnostics
// ============================================================

float rms_pcm(
    double energy,

    uint32_t samples
) {
    if (samples == 0) {

        return 0.0f;
    }

    return static_cast<float>(

        std::sqrt(

            energy /

            static_cast<double>(samples)
        ) *

        32768.0
    );
}

float reduction_db(
    double input_energy,

    double output_energy
) {
    constexpr double FLOOR = 1e-12;

    return static_cast<float>(

        10.0 *

        std::log10(

            (input_energy + FLOOR) /

            (output_energy + FLOOR)
        )
    );
}

void report_statistics()
{
    const int64_t now =

        esp_timer_get_time();

    if (
        now - last_report_us <
        30000000
    ) {

        return;
    }

    const uint32_t average_us =

        metrics.processed_blocks != 0

        ? static_cast<uint32_t>(

            metrics.processing_total_us /

            metrics.processed_blocks
        )

        : 0;

    const float mic_rms =

        rms_pcm(

            metrics.microphone_energy,

            metrics.energy_samples
        );

    const float ref_rms =

        rms_pcm(

            metrics.reference_energy,

            metrics.energy_samples
        );

    const float out_rms =

        rms_pcm(

            metrics.output_energy,

            metrics.energy_samples
        );

    const float echo_rms =

        rms_pcm(

            metrics.estimated_echo_energy,

            metrics.energy_samples
        );

    float weight_energy = 0.0f;

    for (
        uint32_t i = 0;

        i < FILTER_TAPS;

        ++i
    ) {

        weight_energy +=

            weights[i] *

            weights[i];
    }

    ESP_LOGI(

        TAG,

        "AEC | blocks=%lu taps=%lu "
        "avg_us=%lu max_us=%lu "
        "ref_max_us=%lu corr_max_us=%lu "
        "bypass=%d",

        (unsigned long)
            metrics.processed_blocks,

        (unsigned long)FILTER_TAPS,

        (unsigned long)average_us,

        (unsigned long)
            metrics.processing_max_us,

        (unsigned long)
            metrics.reference_max_us,

        (unsigned long)
            metrics.correlation_max_us,

        FORCE_BYPASS ? 1 : 0
    );

    ESP_LOGI(

        TAG,

        "AEC SIGNAL | mic_rms=%.1f "
        "ref_rms=%.1f echo_rms=%.1f "
        "out_rms=%.1f reduction_db=%.2f "
        "mic_peak=%lu out_peak=%lu",

        mic_rms,

        ref_rms,

        echo_rms,

        out_rms,

        reduction_db(

            metrics.microphone_energy,

            metrics.output_energy
        ),

        (unsigned long)
            metrics.microphone_peak,

        (unsigned long)
            metrics.output_peak
    );

    ESP_LOGI(

        TAG,

        "AEC ADAPT | trained=%lu "
        "updates=%lu doubletalk=%lu "
        "quiet=%lu weight_norm=%.4f "
        "clamps=%lu resets=%lu",

        (unsigned long)trained_blocks,

        (unsigned long)
            metrics.adapted_samples,

        (unsigned long)
            metrics.double_talk_blocks,

        (unsigned long)
            metrics.quiet_reference_blocks,

        std::sqrt(weight_energy),

        (unsigned long)
            metrics.safety_clamps,

        (unsigned long)
            metrics.filter_resets
    );

    // Only an approximate ERLE measurement.
    //
    // The automatic double-talk detector
    // cannot guarantee far-end-only activity.

    ESP_LOGI(

        TAG,

        "AEC ERLE | estimate=%.2f "
        "samples=%lu",

        metrics.far_samples != 0

        ? reduction_db(

            metrics.far_microphone_energy,

            metrics.far_output_energy
        )

        : 0.0f,

        (unsigned long)
            metrics.far_samples
    );

    ESP_LOGI(

        TAG,

        "AEC DELAY | configured=%lu "
        "candidate=%lu correlation=%.3f "
        "configured_corr=%.3f scans=%lu",

        (unsigned long)
            REFERENCE_DELAY_MS,

        (unsigned long)(

            reported_delay *

            1000 /

            SAMPLE_RATE
        ),

        reported_correlation,

        configured_correlation,

        (unsigned long)
            metrics.correlation_scans
    );

    ESP_LOGI(

        TAG,

        "AEC BUF | ref_blocks=%lu "
        "mic_blocks=%lu missing=%lu "
        "gaps=%lu valid=%lu",

        (unsigned long)
            metrics.reference_blocks,

        (unsigned long)
            metrics.microphone_blocks,

        (unsigned long)
            metrics.missing_reference,

        (unsigned long)
            metrics.stream_gaps,

        (unsigned long)
            reference_valid
    );

    constexpr uint32_t CAPS =

        MALLOC_CAP_INTERNAL |

        MALLOC_CAP_8BIT;

    ESP_LOGI(

        TAG,

        "AEC MEM | free=%lu largest=%lu "
        "minimum=%lu",

        (unsigned long)

            heap_caps_get_free_size(
                CAPS
            ),

        (unsigned long)

            heap_caps_get_largest_free_block(
                CAPS
            ),

        (unsigned long)

            heap_caps_get_minimum_free_size(
                CAPS
            )
    );

    metrics = {};

    last_report_us = now;
}

} // anonymous namespace

// ============================================================
// Public interface
// ============================================================

namespace aec {

bool initialize()
{
    if (!ENABLE_AEC) {

        ESP_LOGW(

            TAG,

            "Custom NLMS AEC disabled"
        );

        return false;
    }

    if (initialization_attempted) {

        return ready;
    }

    initialization_attempted = true;

    constexpr uint32_t CAPS =

        MALLOC_CAP_INTERNAL |

        MALLOC_CAP_8BIT;

    // No dynamic allocations are performed
    // by the custom AEC module.

    const size_t static_buffer_bytes =

        sizeof(reference_48k) +

        sizeof(reference_16k) +

        sizeof(reference_ring) +

        sizeof(weights) +

        sizeof(history) +

        sizeof(delay_scores) +

        sizeof(delay_observations);

    ESP_LOGI(

        TAG,

        "Initializing custom NLMS AEC"
    );

    ESP_LOGI(

        TAG,

        "AEC CONFIG | rate=%lu "
        "block=%lu taps=%lu "
        "tail_ms=%.1f delay_ms=%lu",

        (unsigned long)SAMPLE_RATE,

        (unsigned long)BLOCK_SAMPLES,

        (unsigned long)FILTER_TAPS,

        FILTER_TAPS *

            1000.0f /

            SAMPLE_RATE,

        (unsigned long)
            REFERENCE_DELAY_MS
    );

    ESP_LOGI(

        TAG,

        "AEC MEMORY | buffers=%zu "
        "heap=%lu largest=%lu",

        static_buffer_bytes,

        (unsigned long)

            heap_caps_get_free_size(
                CAPS
            ),

        (unsigned long)

            heap_caps_get_largest_free_block(
                CAPS
            )
    );

    ready = true;

    reset_stream();

    last_report_us =

        esp_timer_get_time();

    ESP_LOGI(

        TAG,

        "Custom NLMS AEC ready"
    );

    return true;
}

bool is_ready()
{
    return ready;
}

// ============================================================
// Reset reference and adaptive filter state
// ============================================================

void reset_stream()
{
    reference_write = 0;

    reference_valid = 0;

    reference_generation = 0;

    last_processed_generation = 0;

    stream_gap_count = 0;

    reference_resampler.reset();

    std::memset(

        reference_ring,

        0,

        sizeof(reference_ring)
    );

    reset_adaptive_filter();

    delay_scan_counter = 0;

    delay_scan_count = 0;

    reported_delay = 0;

    reported_correlation = 0.0f;

    configured_correlation = 0.0f;

    std::memset(

        delay_scores,

        0,

        sizeof(delay_scores)
    );

    std::memset(

        delay_observations,

        0,

        sizeof(delay_observations)
    );

    metrics = {};
}

// ============================================================
// Capture final WM8960 playback PCM
// ============================================================

void capture_reference(

    const int16_t *stereo,

    size_t frames
) {
    if (

        !ready ||

        stereo == nullptr ||

        frames != HW_FRAMES

    ) {

        return;
    }

    const int64_t start =

        esp_timer_get_time();

    // ========================================================
    // Stereo to mono
    // ========================================================

    for (
        uint32_t i = 0;

        i < HW_FRAMES;

        ++i
    ) {

        const int32_t left =

            stereo[i * 2];

        const int32_t right =

            stereo[i * 2 + 1];

        reference_48k[i] =

            static_cast<int16_t>(

                (left + right) / 2
            );
    }

    // ========================================================
    // Independent anti-aliased downsampling
    // ========================================================

    reference_resampler.

        downsample_48k_to_16k(

            reference_48k,

            reference_16k
        );

    for (
        uint32_t i = 0;

        i < BLOCK_SAMPLES;

        ++i
    ) {

        reference_ring[

            reference_write &

            REF_RING_MASK

        ] = reference_16k[i];

        ++reference_write;
    }

    reference_valid =

        std::min<uint32_t>(

            reference_valid +

            BLOCK_SAMPLES,

            REF_RING_SIZE
        );

    ++reference_generation;

    ++metrics.reference_blocks;

    const uint32_t elapsed =

        static_cast<uint32_t>(

            esp_timer_get_time() -

            start
        );

    metrics.reference_max_us =

        std::max<uint32_t>(

            metrics.reference_max_us,

            elapsed
        );
}

// ============================================================
// Process one 10 ms microphone block
// ============================================================

void process_block(int16_t *microphone)
{
    if (

        !ready ||

        microphone == nullptr

    ) {

        return;
    }

    const int64_t start =

        esp_timer_get_time();

    ++metrics.microphone_blocks;

    // ========================================================
    // Validate the reference timeline.
    //
    // The normal audio task performs:
    //
    //     read microphone
    //     process microphone
    //     write speakers
    //
    // Consequently, we expect one new
    // reference block per microphone block.
    // ========================================================

    if (
        !have_reference(
            REFERENCE_DELAY
        )
    ) {

        ++metrics.missing_reference;

        last_processed_generation =

            reference_generation;

        report_statistics();

        return;
    }

    const uint32_t generation_delta =

        reference_generation -

        last_processed_generation;

    last_processed_generation =

        reference_generation;

    if (generation_delta != 1) {

        ++metrics.stream_gaps;

        ++stream_gap_count;

        // Clear reference filter history
        // after a timing discontinuity.

        reset_filter_history();

        if (stream_gap_count >= 3) {

            reset_adaptive_filter();

            stream_gap_count = 0;
        }

        report_statistics();

        return;
    }

    stream_gap_count = 0;

    // ========================================================
    // Estimate reference alignment.
    // ========================================================

    estimate_delay(microphone);

    // ========================================================
    // Determine playback activity
    // ========================================================

    float block_ref_power = 0.0f;

    for (
        uint32_t i = 0;

        i < BLOCK_SAMPLES;

        ++i
    ) {

        const float ref =

            normalized_sample(

                reference_sample(

                    REFERENCE_DELAY,

                    i
                )
            );

        block_ref_power +=

            ref * ref;
    }

    block_ref_power /=

        static_cast<float>(
            BLOCK_SAMPLES
        );

    const bool reference_active =

        block_ref_power >

        MIN_REFERENCE_RMS *

        MIN_REFERENCE_RMS;

    if (!reference_active) {

        ++metrics.quiet_reference_blocks;
    }

    // ========================================================
    // Double-talk detection
    // ========================================================

    if (detect_double_talk()) {

        double_talk_hold =

            DOUBLE_TALK_HOLD;

    } else if (double_talk_hold > 0) {

        --double_talk_hold;
    }

    const bool double_talk =

        double_talk_hold > 0;

    if (double_talk) {

        ++metrics.double_talk_blocks;
    }

    float adaptation_rate =

        ADAPT_RATE;

    if (double_talk) {

        adaptation_rate =

            DOUBLE_TALK_RATE;
    }

    if (!reference_active) {

        adaptation_rate = 0.0f;
    }

    // ========================================================
    // Adaptive echo cancellation
    // ========================================================

    float mic_power = 0.0f;

    float output_power = 0.0f;

    float echo_power = 0.0f;

    float cross_power = 0.0f;

    uint32_t block_updates = 0;

    for (
        uint32_t i = 0;

        i < BLOCK_SAMPLES;

        ++i
    ) {

        const int16_t original_pcm =

            microphone[i];

        const float mic =

            normalized_sample(

                original_pcm
            );

        const float ref =

            normalized_sample(

                reference_sample(

                    REFERENCE_DELAY,

                    i
                )
            );

        // Update adaptive FIR history.

        const float *window =

            push_history(ref);

        // Estimate acoustic echo.

        constexpr float MIN_WINDOW_ENERGY = 1e-8f;

        float estimated_echo = 0.0f;

        if (rolling_energy > MIN_WINDOW_ENERGY) {
            estimated_echo = estimate_echo(window);
        }
        if (
            !std::isfinite(
                estimated_echo
            )
        ) {

            reset_adaptive_filter();

            estimated_echo = 0.0f;
        }

        // Subtract estimated echo from mic.

        const float error =

            mic - estimated_echo;

        // Do not adapt using clipped
        // microphone samples.

        const bool mic_clipped =

            magnitude(original_pcm) >=

            32000;

        // Update the filter model.

        if (
            adaptation_rate > 0.0f &&
            rolling_energy > EPSILON &&
            !mic_clipped &&
            (i % ADAPT_INTERVAL == 0)
        ) {
            update_weights(
                window,
                error,
                adaptation_rate
            );

            ++block_updates;
        }

        const int16_t cleaned_pcm =

            to_pcm16(error);

        if (!FORCE_BYPASS) {

            microphone[i] =

                cleaned_pcm;
        }

        // Measure statistics without
        // using per-sample double math.

        mic_power +=

            mic * mic;

        output_power +=

            error * error;

        echo_power +=

            estimated_echo *

            estimated_echo;

        cross_power +=

            mic *

            estimated_echo;

        metrics.microphone_peak =

            std::max<uint32_t>(

                metrics.microphone_peak,

                magnitude(original_pcm)
            );

        metrics.output_peak =

            std::max<uint32_t>(

                metrics.output_peak,

                magnitude(cleaned_pcm)
            );
    }

    // ========================================================
    // Numerical safety
    // ========================================================

    validate_weights();

    refresh_history_energy();

    if (
        reference_active &&
        !double_talk &&
        block_updates > 0 &&
        trained_blocks < TRAINING_BLOCKS
    ) {

        ++trained_blocks;
    }

    // ========================================================
    // Update double-talk detector
    // ========================================================

    constexpr float INV_BLOCK =

        1.0f /

        static_cast<float>(
            BLOCK_SAMPLES
        );

    constexpr float SMOOTHING = 0.2f;

    previous_mic_power +=

        SMOOTHING *

        (

            mic_power * INV_BLOCK -

            previous_mic_power
        );

    previous_echo_power +=

        SMOOTHING *

        (

            echo_power * INV_BLOCK -

            previous_echo_power
        );

    previous_cross_power +=

        SMOOTHING *

        (

            cross_power * INV_BLOCK -

            previous_cross_power
        );

    previous_ref_power +=

        SMOOTHING *

        (

            block_ref_power -

            previous_ref_power
        );

    // ========================================================
    // Update statistics
    // ========================================================

    ++metrics.processed_blocks;

    metrics.adapted_samples +=

        block_updates;

    metrics.microphone_energy +=

        mic_power;

    metrics.output_energy +=

        output_power;

    metrics.reference_energy +=

        block_ref_power *

        BLOCK_SAMPLES;

    metrics.estimated_echo_energy +=

        echo_power;

    metrics.energy_samples +=

        BLOCK_SAMPLES;

    // Approximate far-end-only statistics.

    if (
        reference_active &&
        !double_talk
    ) {

        metrics.far_microphone_energy +=

            mic_power;

        metrics.far_output_energy +=

            output_power;

        metrics.far_samples +=

            BLOCK_SAMPLES;
    }

    const uint32_t elapsed =

        static_cast<uint32_t>(

            esp_timer_get_time() -

            start
        );

    metrics.processing_total_us +=

        elapsed;

    metrics.processing_max_us =

        std::max<uint32_t>(

            metrics.processing_max_us,

            elapsed
        );

    report_statistics();
}

} // namespace aec
