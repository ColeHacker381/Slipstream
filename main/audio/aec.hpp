#pragma once

#include <cstddef>
#include <cstdint>

namespace aec {

/*
 * Initialize the Espressif AEC engine.
 *
 * Returns false if insufficient memory
 * or initialization fails.
 */
bool initialize();

bool is_ready();

/*
 * Capture the actual final speaker output.
 *
 * Input:
 *     48 kHz stereo PCM16.
 *
 * Called after mixing and limiting.
 */
void capture_reference(
    const int16_t *stereo,
    size_t frames
);

/*
 * Process exactly one 10 ms block:
 *
 *     160 samples
 *     16 kHz mono PCM16
 *
 * The AEC engine internally adapts
 * its own frame size.
 *
 * If unavailable, PCM is unchanged.
 */
void process_block(
    int16_t *microphone
);

/*
 * Clear stream alignment and buffering.
 */
void reset_stream();

}