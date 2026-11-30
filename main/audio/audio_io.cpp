
#include "audio_io.hpp"
#include "aec.hpp"

#include <algorithm>
#include <cstdint>

#include "phone_audio.hpp"
#include "priority_mixer.hpp"
#include "rx_output_stage.hpp"

#include "driver/i2s_std.h"
#include "freertos/FreeRTOS.h"

#include "esp_log.h"
#include "esp_check.h"
#include "esp_timer.h"

namespace {

constexpr const char *TAG = "audio_io";

constexpr uint32_t HARDWARE_SAMPLE_RATE = 48000;

constexpr size_t FRAMES_PER_BLOCK = 480;
constexpr size_t SAMPLES_PER_BLOCK =
    FRAMES_PER_BLOCK * 2;

constexpr size_t BLOCK_BYTES =
    SAMPLES_PER_BLOCK * sizeof(int16_t);

// Existing WM8960 connections.
constexpr gpio_num_t I2S_BCLK = GPIO_NUM_16;
constexpr gpio_num_t I2S_LRCLK = GPIO_NUM_25;
constexpr gpio_num_t I2S_DOUT = GPIO_NUM_4;
constexpr gpio_num_t I2S_DIN = GPIO_NUM_17;

constexpr bool ENABLE_PHONE_AUDIO = true;

// Preserve the validated reporting interval.
constexpr int64_t REPORT_INTERVAL_US = 10000000;

i2s_chan_handle_t tx_handle = nullptr;
i2s_chan_handle_t rx_handle = nullptr;

bool phone_audio_ready = false;

// Existing H19 playback processing.
audio::PriorityMixer priority_mixer;
audio::RxOutputStage output_stage;

// Fixed buffers.
int16_t phone_pcm[SAMPLES_PER_BLOCK] = {};
int16_t mixed_output[SAMPLES_PER_BLOCK] = {};
float mixed_float[SAMPLES_PER_BLOCK] = {};

// ============================================================
// Mixer diagnostics
// ============================================================

uint32_t mix_blocks = 0;
uint32_t mix_peak = 0;
uint32_t mix_max_us = 0;
uint32_t mix_limited_frames = 0;
uint32_t mix_safety_clamps = 0;

// D1.8.4 ducking diagnostics.
uint32_t speech_blocks = 0;
uint32_t ducked_blocks = 0;
uint32_t duck_events = 0;
uint32_t release_events = 0;

bool previous_ducking = false;

float min_bt_gain_db =
    audio::PriorityMixer::BT_NORMAL_DB;

float max_bt_gain_db =
    audio::PriorityMixer::BT_NORMAL_DB;

int64_t last_report_us = 0;

// ============================================================
// Periodic reporting
// ============================================================

void report_phone_audio()
{
    const int64_t now = esp_timer_get_time();

    if (now - last_report_us < REPORT_INTERVAL_US) {
        return;
    }

    phone_audio::Stats stats = {};

    phone_audio::read_and_reset_stats(stats);

    ESP_LOGI(
        TAG,
        "PHONE | rx=%lu consumed=%lu "
        "dropped=%lu missing=%lu errors=%lu peak=%lu",
        (unsigned long)stats.received_blocks,
        (unsigned long)stats.consumed_blocks,
        (unsigned long)stats.dropped_blocks,
        (unsigned long)stats.missing_blocks,
        (unsigned long)stats.read_errors,
        (unsigned long)stats.peak
    );

    ESP_LOGI(
        TAG,
        "MIX | blocks=%lu peak=%lu "
        "max_us=%lu limited=%lu clamps=%lu",
        (unsigned long)mix_blocks,
        (unsigned long)mix_peak,
        (unsigned long)mix_max_us,
        (unsigned long)mix_limited_frames,
        (unsigned long)mix_safety_clamps
    );

    ESP_LOGI(
        TAG,
        "DUCK | speech=%lu ducked=%lu "
        "starts=%lu releases=%lu "
        "gain=%.1f min=%.1f max=%.1f active=%d",
        (unsigned long)speech_blocks,
        (unsigned long)ducked_blocks,
        (unsigned long)duck_events,
        (unsigned long)release_events,
        (double)priority_mixer.current_bt_gain_db(),
        (double)min_bt_gain_db,
        (double)max_bt_gain_db,
        priority_mixer.ducking() ? 1 : 0
    );

    mix_blocks = 0;
    mix_peak = 0;
    mix_max_us = 0;
    mix_limited_frames = 0;
    mix_safety_clamps = 0;

    speech_blocks = 0;
    ducked_blocks = 0;
    duck_events = 0;
    release_events = 0;

    min_bt_gain_db =
        priority_mixer.current_bt_gain_db();

    max_bt_gain_db =
        min_bt_gain_db;

    last_report_us = now;
}

// ============================================================
// Physical codec output
// ============================================================

esp_err_t write_to_codec(
    const void *samples,
    size_t bytes
)
{
    size_t bytes_written = 0;

    const esp_err_t err =

        i2s_channel_write(

            tx_handle,

            samples,

            bytes,

            &bytes_written,

            portMAX_DELAY
        );

    if (err != ESP_OK) {

        aec::reset_stream();

        return err;
    }

    if (bytes_written != bytes) {

        ESP_LOGW(

            TAG,

            "Short TX write: %zu / %zu",

            bytes_written,

            bytes
        );

        aec::reset_stream();

        return ESP_OK;
    }

    // D1.8.6e:
    //
    // Capture the exact PCM submitted to
    // the WM8960 after mixing, ducking
    // and limiting.
    //
    // Calling this here also captures
    // RF-only playback.

    if (bytes == BLOCK_BYTES) {

        aec::capture_reference(

            static_cast<const int16_t *>(
                samples
            ),

            FRAMES_PER_BLOCK
        );
    }

    return ESP_OK;
}

} // anonymous namespace

namespace audio {

esp_err_t init_output()
{
    return init_full_duplex();
}

esp_err_t init_input()
{
    return init_full_duplex();
}

// ============================================================
// WM8960 full-duplex initialization
// ============================================================

esp_err_t init_full_duplex()
{
    ESP_LOGI(
        TAG,
        "Initializing full-duplex WM8960 I2S"
    );

    i2s_chan_config_t channel_config =
        I2S_CHANNEL_DEFAULT_CONFIG(
            I2S_NUM_0,
            I2S_ROLE_MASTER
        );

    ESP_RETURN_ON_ERROR(
        i2s_new_channel(
            &channel_config,
            &tx_handle,
            &rx_handle
        ),
        TAG,
        "WM8960 I2S allocation failed"
    );

    // WM8960 transmit configuration.
    i2s_std_config_t tx_config = {};

    tx_config.clk_cfg =
        I2S_STD_CLK_DEFAULT_CONFIG(
            HARDWARE_SAMPLE_RATE
        );

    tx_config.slot_cfg =
        I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
            I2S_DATA_BIT_WIDTH_16BIT,
            I2S_SLOT_MODE_STEREO
        );

    tx_config.gpio_cfg.mclk =
        I2S_GPIO_UNUSED;

    tx_config.gpio_cfg.bclk =
        I2S_BCLK;

    tx_config.gpio_cfg.ws =
        I2S_LRCLK;

    tx_config.gpio_cfg.dout =
        I2S_DOUT;

    tx_config.gpio_cfg.din =
        I2S_GPIO_UNUSED;

    // WM8960 receive configuration.
    i2s_std_config_t rx_config = {};

    rx_config.clk_cfg =
        I2S_STD_CLK_DEFAULT_CONFIG(
            HARDWARE_SAMPLE_RATE
        );

    rx_config.slot_cfg =
        I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
            I2S_DATA_BIT_WIDTH_16BIT,
            I2S_SLOT_MODE_STEREO
        );

    rx_config.gpio_cfg.mclk =
        I2S_GPIO_UNUSED;

    rx_config.gpio_cfg.bclk =
        I2S_BCLK;

    rx_config.gpio_cfg.ws =
        I2S_LRCLK;

    rx_config.gpio_cfg.dout =
        I2S_GPIO_UNUSED;

    rx_config.gpio_cfg.din =
        I2S_DIN;

    ESP_RETURN_ON_ERROR(
        i2s_channel_init_std_mode(
            tx_handle,
            &tx_config
        ),
        TAG,
        "WM8960 TX configuration failed"
    );

    ESP_RETURN_ON_ERROR(
        i2s_channel_init_std_mode(
            rx_handle,
            &rx_config
        ),
        TAG,
        "WM8960 RX configuration failed"
    );

    ESP_RETURN_ON_ERROR(
        i2s_channel_enable(tx_handle),
        TAG,
        "WM8960 TX enable failed"
    );

    ESP_RETURN_ON_ERROR(
        i2s_channel_enable(rx_handle),
        TAG,
        "WM8960 RX enable failed"
    );

    ESP_LOGI(
        TAG,
        "WM8960 I2S0 ready: 48 kHz stereo"
    );

    // Reset playback processing.
    priority_mixer.reset();
    output_stage.reset();

    previous_ducking = false;

    speech_blocks = 0;
    ducked_blocks = 0;
    duck_events = 0;
    release_events = 0;

    min_bt_gain_db =
        PriorityMixer::BT_NORMAL_DB;

    max_bt_gain_db =
        PriorityMixer::BT_NORMAL_DB;

    last_report_us =
        esp_timer_get_time();

    // Initialize the adaptive phone audio receiver.
    if (ENABLE_PHONE_AUDIO) {

        const esp_err_t phone_error =
            phone_audio::initialize();

        if (phone_error == ESP_OK) {

            phone_audio_ready = true;

            ESP_LOGI(
                TAG,
                "D1.8.4 phone audio enabled"
            );

            ESP_LOGI(
                TAG,
                "I2S1 slave RX: "
                "BCLK=26 WS=27 DIN=34"
            );

            ESP_LOGI(
                TAG,
                "Bluetooth + RF priority mixing active"
            );

            ESP_LOGI(
                TAG,
                "Ducking: normal=%.1f dB "
                "ducked=%.1f dB RF=%.1f dB",
                (double)PriorityMixer::BT_NORMAL_DB,
                (double)PriorityMixer::BT_DUCKED_DB,
                (double)PriorityMixer::RF_GAIN_DB
            );

            ESP_LOGI(
                TAG,
                "Ducking timing: attack=%lu ms "
                "hold=%lu ms release=%lu ms",
                (unsigned long)PriorityMixer::ATTACK_MS,
                (unsigned long)PriorityMixer::HOLD_MS,
                (unsigned long)PriorityMixer::RELEASE_MS
            );

        } else {

            phone_audio_ready = false;

            ESP_LOGE(
                TAG,
                "Phone audio initialization failed: %s",
                esp_err_to_name(phone_error)
            );

            ESP_LOGW(
                TAG,
                "Continuing with RF intercom only"
            );
        }
    }

    return ESP_OK;
}

// ============================================================
// Microphone input -- unchanged
// ============================================================

esp_err_t read(
    void *samples,
    size_t bytes,
    size_t *bytes_read
)
{
    return i2s_channel_read(
        rx_handle,
        samples,
        bytes,
        bytes_read,
        portMAX_DELAY
    );
}

// ============================================================
// D1.8.4 speech-aware playback
// ============================================================

esp_err_t write(
    const void *samples,
    size_t bytes,
    bool rf_speech_active
)
{
    if (samples == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    // Preserve behavior for other tests and
    // configurations without phone audio.
    if (!phone_audio_ready ||
        bytes != BLOCK_BYTES) {

        return write_to_codec(
            samples,
            bytes
        );
    }

    const int64_t start_us =
        esp_timer_get_time();

    const auto *rf_pcm =
        static_cast<const int16_t *>(samples);

    // Nonblocking adaptive PCM receiver.
    phone_audio::read_block(phone_pcm);

    // D1.8.4:
    // Use the remote speech metadata carried
    // alongside the currently playing audio.
    //
    // Never use local microphone VAD here.
    priority_mixer.set_rf_speech_active(
        rf_speech_active
    );

    if (rf_speech_active) {
        ++speech_blocks;
    }

    // Mix stereo Bluetooth PCM and received
    // intercom voice without premature clipping.
    priority_mixer.process_block_float(
        phone_pcm,
        rf_pcm,
        mixed_float,
        SAMPLES_PER_BLOCK
    );

    // Record mixer state AFTER its gain update.
    const bool currently_ducking =
        priority_mixer.ducking();

    if (currently_ducking) {
        ++ducked_blocks;
    }

    if (currently_ducking &&
        !previous_ducking) {

        ++duck_events;
    }

    if (!currently_ducking &&
        previous_ducking) {

        ++release_events;
    }

    previous_ducking =
        currently_ducking;

    // Measure gain only periodically to avoid
    // performing unnecessary logarithms every
    // 10 ms audio block.
    if ((mix_blocks % 5) == 0) {

        const float gain_db =
            priority_mixer.current_bt_gain_db();

        min_bt_gain_db =
            std::min(
                min_bt_gain_db,
                gain_db
            );

        max_bt_gain_db =
            std::max(
                max_bt_gain_db,
                gain_db
            );
    }

    // Existing headphone output protection.
    RxOutputStats output_stats = {};

    output_stage.process_block(
        mixed_float,
        mixed_output,
        FRAMES_PER_BLOCK,
        output_stats
    );

    mix_limited_frames +=
        output_stats.limited_frames;

    mix_safety_clamps +=
        output_stats.safety_clamps;

    for (size_t i = 0;
         i < SAMPLES_PER_BLOCK;
         ++i) {

        const int32_t sample =
            mixed_output[i];

        const uint32_t absolute =
            static_cast<uint32_t>(
                sample < 0 ? -sample : sample
            );

        mix_peak = std::max(
            mix_peak,
            absolute
        );
    }

    const uint32_t elapsed_us =
        static_cast<uint32_t>(
            esp_timer_get_time() - start_us
        );

    mix_max_us =
        std::max(
            mix_max_us,
            elapsed_us
        );

    ++mix_blocks;

    const esp_err_t result =
        write_to_codec(
            mixed_output,
            sizeof(mixed_output)
        );

    // No new per-frame serial logs.
    report_phone_audio();

    return result;
}

} // namespace audio
