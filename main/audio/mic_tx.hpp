#pragma once

#include <cstddef>
#include <cstdint>

#include "esp_err.h"
#include "driver/i2s_std.h"

namespace mic_tx {

/*
 * Start the microphone transmission worker.
 *
 * The I2S channel must already be initialized
 * and enabled by phone_audio.
 */
esp_err_t initialize(
    i2s_chan_handle_t channel
);

/*
 * Submit processed 16 kHz mono PCM.
 *
 * Nonblocking.
 * Called by the existing DSP audio task.
 */
bool submit(
    const int16_t *samples,
    size_t count
);

bool is_ready();

}