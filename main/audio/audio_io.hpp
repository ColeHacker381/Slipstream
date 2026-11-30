#pragma once

#include <cstddef>
#include <esp_err.h>

namespace audio {

/* Historical H1/H2 entry points. */
esp_err_t init_output();
esp_err_t init_input();

esp_err_t init_full_duplex();

esp_err_t read(
    void *samples,
    size_t bytes,
    size_t *bytes_read
);

/*
 * RF playback with optional remote speech metadata.
 *
 * rf_speech_active must correspond to the RF
 * samples supplied in this particular block.
 *
 * Existing callers default to no ducking.
 */
esp_err_t write(
    const void *samples,
    size_t bytes,
    bool rf_speech_active = false
);

}