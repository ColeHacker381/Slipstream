
#include "mic_tx.hpp"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstring>

#include "esp_log.h"
#include "esp_timer.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {

constexpr char TAG[] = "mic_tx";

// ============================================================
// Microphone configuration
// ============================================================

constexpr uint32_t MIC_RATE = 16000;

constexpr uint32_t I2S_RATE = 48000;

constexpr uint32_t COPIES_PER_SAMPLE = 3;

constexpr uint32_t MIC_BLOCK = 160;

constexpr uint32_t I2S_FRAMES =
    MIC_BLOCK * COPIES_PER_SAMPLE;

constexpr uint32_t I2S_SAMPLES =
    I2S_FRAMES * 2;

constexpr uint32_t BLOCK_BYTES =
    I2S_SAMPLES * sizeof(uint16_t);

static_assert(
    I2S_RATE ==
    MIC_RATE * COPIES_PER_SAMPLE
);

// ============================================================
// Redundant microphone transport
// ============================================================

constexpr uint16_t META_MARKER = 0x8000;

constexpr uint16_t META_SEQUENCE_MASK = 0x0FFF;

uint16_t sequence = 0;

uint16_t make_metadata(
    uint16_t seq,
    unsigned copy
) {
    return static_cast<uint16_t>(
        META_MARKER |

        ((copy & 3u) << 12) |

        (seq & META_SEQUENCE_MASK)
    );
}

// ============================================================
// SPSC microphone ring
// ============================================================

constexpr uint32_t RING_SIZE = 1024;

constexpr uint32_t RING_MASK = RING_SIZE - 1;

constexpr uint32_t TARGET = 480;

constexpr uint32_t PREFILL = 480;

constexpr uint32_t LOW_WATERMARK = 240;

constexpr uint32_t HIGH_WATERMARK = 800;

static_assert(
    (RING_SIZE & RING_MASK) == 0
);

alignas(4) int16_t pcm_ring[RING_SIZE] = {};

std::atomic<uint32_t> write_index{0};

std::atomic<uint32_t> read_index{0};

std::atomic<bool> reset_requested{false};

std::atomic<bool> ready{false};

i2s_chan_handle_t tx_channel = nullptr;

// ============================================================
// Static worker buffers
// ============================================================

int16_t microphone_block[MIC_BLOCK] = {};

alignas(4) uint16_t transport_block[
    I2S_SAMPLES
] = {};

// ============================================================
// Adaptive clock synchronization
// ============================================================

constexpr uint32_t Q16_ONE = 65536;

constexpr float KP = 2.0f;

constexpr float KI = 0.01f;

constexpr float ALPHA = 0.04f;

constexpr int32_t MAX_PPM = 5000;

uint32_t phase_q16 = 0;

float filtered_occupancy =
    static_cast<float>(TARGET);

float integral_ppm = 0;

int32_t current_ppm = 0;

bool playback_started = false;

int16_t last_sample = 0;

// ============================================================
// Statistics
// ============================================================

std::atomic<uint32_t> submitted{0};

std::atomic<uint32_t> dropped{0};

uint32_t source_used = 0;

uint32_t sent_samples = 0;

uint32_t underflows = 0;

uint32_t concealed_samples = 0;

uint32_t write_errors = 0;

uint32_t prebuffers = 0;

uint32_t resyncs = 0;

uint32_t peak = 0;

// ============================================================
// Ring helpers
// ============================================================

uint32_t available_samples()
{
    const uint32_t r =
        read_index.load(
            std::memory_order_acquire
        );

    const uint32_t w =
        write_index.load(
            std::memory_order_acquire
        );

    return w - r;
}

void reset_controller()
{
    phase_q16 = 0;

    filtered_occupancy =
        static_cast<float>(TARGET);

    integral_ppm = 0;

    current_ppm = 0;
}

void resynchronize()
{
    read_index.store(
        write_index.load(
            std::memory_order_acquire
        ),
        std::memory_order_release
    );

    playback_started = false;

    reset_controller();

    ++resyncs;
}

// ============================================================
// Rate adjustment
// ============================================================

uint32_t calculate_step(
    uint32_t occupancy
) {
    filtered_occupancy +=
        ALPHA *
        (
            static_cast<float>(occupancy) -
            filtered_occupancy
        );

    const float error =
        filtered_occupancy -
        static_cast<float>(TARGET);

    integral_ppm +=
        KI * error;

    integral_ppm =
        std::clamp<float>(
            integral_ppm,
            -1000.0f,
            1000.0f
        );

    float ppm =
        KP * error +
        integral_ppm;

    // Emergency occupancy adjustments.

    if (occupancy < LOW_WATERMARK) {

        ppm -=
            static_cast<float>(
                LOW_WATERMARK - occupancy
            ) * 10.0f;
    }

    if (occupancy > HIGH_WATERMARK) {

        ppm +=
            static_cast<float>(
                occupancy - HIGH_WATERMARK
            ) * 10.0f;
    }

    ppm =
        std::clamp<float>(
            ppm,
            -static_cast<float>(MAX_PPM),
            static_cast<float>(MAX_PPM)
        );

    current_ppm =
        static_cast<int32_t>(ppm);

    int64_t adjustment =
        static_cast<int64_t>(current_ppm) *
        Q16_ONE;

    adjustment +=
        adjustment >= 0
        ? 500000
        : -500000;

    adjustment /= 1000000;

    return static_cast<uint32_t>(
        static_cast<int32_t>(Q16_ONE) +
        static_cast<int32_t>(adjustment)
    );
}

int16_t interpolate(
    int16_t a,
    int16_t b,
    uint32_t phase
) {
    const int32_t difference =
        static_cast<int32_t>(b) -
        static_cast<int32_t>(a);

    const int64_t product =
        static_cast<int64_t>(difference) *
        phase;

    const int32_t output =
        static_cast<int32_t>(a) +
        static_cast<int32_t>(
            product >> 16
        );

    return static_cast<int16_t>(
        std::clamp<int32_t>(
            output,
            -32768,
            32767
        )
    );
}

// ============================================================
// Underflow concealment
// ============================================================

void conceal_block()
{
    // Fade the last valid sample to zero.
    //
    // Keep the transport clock and sequence
    // running even when actual microphone
    // data is temporarily unavailable.

    for (
        uint32_t i = 0;
        i < MIC_BLOCK;
        ++i
    ) {

        microphone_block[i] =
            static_cast<int16_t>(
                static_cast<int32_t>(
                    last_sample
                ) *

                static_cast<int32_t>(
                    MIC_BLOCK - 1 - i
                ) /

                static_cast<int32_t>(
                    MIC_BLOCK - 1
                )
            );
    }

    last_sample = 0;

    concealed_samples += MIC_BLOCK;
}

// ============================================================
// Render 160 clock-corrected mono samples
// ============================================================

bool render_microphone()
{
    if (
        reset_requested.exchange(
            false,
            std::memory_order_acq_rel
        )
    ) {

        resynchronize();

        conceal_block();

        return false;
    }

    const uint32_t r =
        read_index.load(
            std::memory_order_relaxed
        );

    const uint32_t w =
        write_index.load(
            std::memory_order_acquire
        );

    const uint32_t available =
        w - r;

    if (available > RING_SIZE) {

        resynchronize();

        conceal_block();

        return false;
    }

    bool fade_in = false;

    if (!playback_started) {

        if (available < PREFILL) {

            conceal_block();

            return false;
        }

        playback_started = true;

        reset_controller();

        fade_in = true;

        ++prebuffers;
    }

    const uint32_t step =
        calculate_step(available);

    // Determine every input sample accessed
    // and every input sample consumed.

    const uint64_t final_position =
        static_cast<uint64_t>(phase_q16) +

        static_cast<uint64_t>(
            MIC_BLOCK - 1
        ) * step;

    const uint64_t end_position =
        static_cast<uint64_t>(phase_q16) +

        static_cast<uint64_t>(
            MIC_BLOCK
        ) * step;

    const uint32_t required =
        (step == Q16_ONE && phase_q16 == 0)

        ? MIC_BLOCK

        : std::max<uint32_t>(

            static_cast<uint32_t>(
                final_position >> 16
            ) + 2,

            static_cast<uint32_t>(
                end_position >> 16
            )
        );

    if (available < required) {

        ++underflows;

        playback_started = false;

        reset_controller();

        conceal_block();

        return false;
    }

    uint32_t cursor = r;

    uint32_t phase = phase_q16;

    if (step == Q16_ONE && phase == 0) {

        // Bit-exact path when no clock
        // correction is required.

        for (
            uint32_t i = 0;
            i < MIC_BLOCK;
            ++i
        ) {

            microphone_block[i] =
                pcm_ring[
                    cursor & RING_MASK
                ];

            ++cursor;
        }

    } else {

        for (
            uint32_t i = 0;
            i < MIC_BLOCK;
            ++i
        ) {

            const int16_t a =
                pcm_ring[
                    cursor & RING_MASK
                ];

            const int16_t b =
                pcm_ring[
                    (cursor + 1) &
                    RING_MASK
                ];

            microphone_block[i] =
                interpolate(
                    a,
                    b,
                    phase
                );

            phase += step;

            cursor += phase >> 16;

            phase &= Q16_ONE - 1;
        }
    }

    phase_q16 = phase;

    source_used +=
        cursor - r;

    read_index.store(
        cursor,
        std::memory_order_release
    );

    if (fade_in) {

        for (
            uint32_t i = 0;
            i < MIC_BLOCK;
            ++i
        ) {

            microphone_block[i] =
                static_cast<int16_t>(
                    (
                        static_cast<int32_t>(
                            microphone_block[i]
                        ) *
                        static_cast<int32_t>(i)
                    ) /
                    static_cast<int32_t>(MIC_BLOCK - 1)
                );
        }
    }

    last_sample =
        microphone_block[MIC_BLOCK - 1];

    return true;
}

// ============================================================
// Redundancy encoding
// ============================================================

void encode_transport_block()
{
    for (
        uint32_t i = 0;
        i < MIC_BLOCK;
        ++i
    ) {

        const int16_t pcm =
            microphone_block[i];

        const int32_t value = pcm;

        const uint32_t magnitude =
            static_cast<uint32_t>(
                value < 0 ? -value : value
            );

        peak =
            std::max<uint32_t>(
                peak,
                magnitude
            );

        const uint16_t sample =
            static_cast<uint16_t>(pcm);

        for (
            unsigned copy = 0;
            copy < COPIES_PER_SAMPLE;
            ++copy
        ) {

            const size_t index =
                (
                    i * COPIES_PER_SAMPLE +
                    copy
                ) * 2;

            transport_block[index] =
                sample;

            transport_block[index + 1] =
                make_metadata(
                    sequence,
                    copy
                );
        }

        sequence =
            static_cast<uint16_t>(
                (sequence + 1) &
                META_SEQUENCE_MASK
            );
    }
}

// ============================================================
// Continuous I2S transmission
// ============================================================

bool transmit_block()
{
    const auto *data =
        reinterpret_cast<const uint8_t *>(
            transport_block
        );

    size_t offset = 0;

    while (offset < BLOCK_BYTES) {

        size_t written = 0;

        const esp_err_t result =
            i2s_channel_write(
                tx_channel,
                data + offset,
                BLOCK_BYTES - offset,
                &written,
                100
            );

        if (written > BLOCK_BYTES - offset) {

            ++write_errors;

            return false;
        }

        offset += written;

        if (result != ESP_OK) {

            ++write_errors;

            if (
                result != ESP_ERR_TIMEOUT ||
                written == 0
            ) {
                return false;
            }
        }

        if (written == 0) {

            ++write_errors;

            return false;
        }
    }

    sent_samples += MIC_BLOCK;

    return true;
}

// ============================================================
// Diagnostics
// ============================================================

void report_statistics()
{
    ESP_LOGI(
        TAG,

        "MIC TX | submitted=%lu used=%lu "
        "sent=%lu queued=%lu ppm=%ld "
        "peak=%lu drop=%lu uf=%lu "
        "conceal=%lu pre=%lu resync=%lu err=%lu",

        (unsigned long)
            submitted.exchange(0),

        (unsigned long)source_used,

        (unsigned long)sent_samples,

        (unsigned long)
            available_samples(),

        (long)current_ppm,

        (unsigned long)peak,

        (unsigned long)
            dropped.exchange(0),

        (unsigned long)underflows,

        (unsigned long)concealed_samples,

        (unsigned long)prebuffers,

        (unsigned long)resyncs,

        (unsigned long)write_errors
    );

    source_used = 0;

    sent_samples = 0;

    underflows = 0;

    concealed_samples = 0;

    prebuffers = 0;

    resyncs = 0;

    write_errors = 0;

    peak = 0;
}

// ============================================================
// Dedicated microphone worker
// ============================================================

void transmitter_task(void *)
{
    int64_t last_report =
        esp_timer_get_time();

    ESP_LOGI(
        TAG,
        "Microphone transmitter running"
    );

    while (true) {

        render_microphone();

        encode_transport_block();

        if (!transmit_block()) {

            // Avoid retaining stale microphone
            // audio during a clock interruption.

            resynchronize();

            last_sample = 0;

            vTaskDelay(1);
        }

        const int64_t now =
            esp_timer_get_time();

        if (
            now - last_report >=
            10000000
        ) {

            report_statistics();

            last_report = now;
        }
    }
}

} // anonymous namespace

// ============================================================
// Public interface
// ============================================================

namespace mic_tx {

esp_err_t initialize(
    i2s_chan_handle_t channel
) {
    if (channel == nullptr) {

        return ESP_ERR_INVALID_ARG;
    }

    if (ready.load()) {

        return ESP_ERR_INVALID_STATE;
    }

    tx_channel = channel;

    reset_controller();

    if (
        xTaskCreatePinnedToCore(
            transmitter_task,

            "phone_mic_tx",

            3072,

            nullptr,

            5,

            nullptr,

            1
        ) != pdPASS
    ) {

        tx_channel = nullptr;

        return ESP_ERR_NO_MEM;
    }

    ready.store(
        true,
        std::memory_order_release
    );

    ESP_LOGI(
        TAG,
        "D1.8.6b redundant mic TX initialized"
    );

    ESP_LOGI(
        TAG,
        "Microphone ring=%lu bytes",
        (unsigned long)sizeof(pcm_ring)
    );

    return ESP_OK;
}

bool is_ready()
{
    return ready.load(
        std::memory_order_acquire
    );
}

bool submit(
    const int16_t *samples,
    size_t count
) {
    if (
        !is_ready() ||
        samples == nullptr ||
        count == 0 ||
        count > RING_SIZE
    ) {

        return false;
    }

    const uint32_t w =
        write_index.load(
            std::memory_order_relaxed
        );

    const uint32_t r =
        read_index.load(
            std::memory_order_acquire
        );

    const uint32_t occupied =
        w - r;

    if (
        occupied > RING_SIZE ||
        count > RING_SIZE - occupied
    ) {

        dropped.fetch_add(count);

        reset_requested.store(
            true,
            std::memory_order_release
        );

        return false;
    }

    const uint32_t pos =
        w & RING_MASK;

    const uint32_t first =
        std::min<uint32_t>(
            static_cast<uint32_t>(count),

            RING_SIZE - pos
        );

    std::memcpy(
        &pcm_ring[pos],
        samples,
        first * sizeof(int16_t)
    );

    if (count > first) {

        std::memcpy(
            &pcm_ring[0],

            samples + first,

            (count - first) *
            sizeof(int16_t)
        );
    }

    write_index.store(
        w + count,
        std::memory_order_release
    );

    submitted.fetch_add(count);

    return true;
}

}
