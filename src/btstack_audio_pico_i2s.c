/*
 * Copyright (C) 2023 BlueKitchen GmbH
 * Copyright (c) 2024 joba-1 <https://github.com/joba-1/PicoW_A2DP>
 * Copyright (c) 2026 xatxa4 <https://github.com/xatxa4/PAB>
 *
 * Derived from BTstack's btstack_audio_pico.c, by way of joba-1/PicoW_A2DP.
 *
 * SPDX-License-Identifier: LicenseRef-BlueKitchen-NonCommercial
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holders nor the names of
 *    contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 * 4. Any redistribution, use, or modification is done solely for
 *    personal benefit and not for any commercial purpose or for
 *    monetary gain.
 *
 * THIS SOFTWARE IS PROVIDED BY BLUEKITCHEN GMBH AND CONTRIBUTORS
 * ``AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL BLUEKITCHEN
 * GMBH OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF
 * THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 *
 * Please inquire about commercial licensing options at
 * contact@bluekitchen-gmbh.com
 */

/*
 * btstack_audio_pico_i2s.c
 *
 * btstack_audio_sink_t on top of audio_out. All this does is own the run loop
 * timer that services the output, and widen the 16 bit PCM the A2DP pipeline
 * produces into the 32 bit frames the DAC wants. The hardware lives in
 * audio_out.c, which knows nothing about Bluetooth.
 */

#define BTSTACK_FILE__ "btstack_audio_pico_i2s.c"

#include "btstack_audio_pico_i2s.h"
#include "audio_out.h"

#include "btstack_config.h"
#include "btstack_debug.h"
#include "btstack_run_loop.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

static pab_audio_playback_t playback_callback;

static btstack_timer_source_t driver_timer_sink;
static bool     sink_active;
static uint8_t  sink_channel_count;
static uint32_t poll_interval_ms;

// scratch for the 16 bit samples coming out of the A2DP pipeline
#define RENDER_FRAMES 1024
static int16_t render_pcm[RENDER_FRAMES * 2];

static void sink_fill(int32_t * dst, uint32_t num_frames, void * context){
    UNUSED(context);

    // a buffer's length follows the rate, so it can outgrow the scratch
    while (num_frames){
        uint32_t frames = (num_frames < RENDER_FRAMES) ? num_frames : RENDER_FRAMES;

#if PAB_AUDIO_PLAYBACK_TIMEINFO
        (*playback_callback)(render_pcm, (uint16_t) frames, NULL);
#else
        (*playback_callback)(render_pcm, (uint16_t) frames);
#endif

        // shift as unsigned; negative operands make the signed shift undefined
        if (sink_channel_count == 1){
            for (uint32_t f = 0; f < frames; f++){
                int32_t sample = (int32_t) ((uint32_t) render_pcm[f] << 16);
                dst[2 * f    ] = sample;
                dst[2 * f + 1] = sample;
            }
        } else {
            for (uint32_t w = 0; w < frames * 2; w++){
                dst[w] = (int32_t) ((uint32_t) render_pcm[w] << 16);
            }
        }

        dst        += frames * 2;
        num_frames -= frames;
    }
}

static void driver_timer_handler_sink(btstack_timer_source_t * ts){

    audio_out_service();

    // says whether a gap was ours: the DMA ran out of audio and played silence.
    // Throttled to once a second so reporting cannot make the problem worse.
    static uint32_t reported, reported_late;
    static uint32_t last_report_ms;
    uint32_t now = btstack_run_loop_get_time_ms();
    if ((uint32_t) (now - last_report_ms) >= 1000){
        last_report_ms = now;
        uint32_t underruns = audio_out_underruns();
        uint32_t late      = audio_out_late_irqs();
        if ((underruns != reported) || (late != reported_late)){
            reported      = underruns;
            reported_late = late;
            printf("I2S             : %lu underruns, %lu late refills\n",
                   (unsigned long) reported, (unsigned long) reported_late);
        }
    }

    btstack_run_loop_set_timer(ts, poll_interval_ms);
    btstack_run_loop_add_timer(ts);
}

static int btstack_audio_pico_sink_init(
    uint8_t channels,
    uint32_t samplerate,
    pab_audio_playback_t playback
){
    btstack_assert(playback != NULL);
    btstack_assert(channels != 0);

    playback_callback  = playback;
    sink_channel_count = channels;

    // the first call starts the clocks at this rate, later ones change it.
    // BTstack calls this between streams, which is what a rate change needs.
    if (!audio_out_init(samplerate) || !audio_out_set_sample_rate(samplerate)){
        printf("I2S             : cannot play %lu Hz\n", (unsigned long) samplerate);
        return -1;
    }

    return 0;
}

static void btstack_audio_pico_sink_set_volume(uint8_t volume){
    if (volume > 127) volume = 127;
    // 127 is unity. 0 is silence, because AVRCP defines it as 0 %: one step of
    // the scale is -42dB, still audible with the phone's slider at the bottom.
    audio_out_set_volume((volume == 0) ? 0 : ((int32_t) volume + 1) * 512);
}

static void btstack_audio_pico_sink_start_stream(void){

    sink_active = true;
    audio_out_start(&sink_fill, NULL);

    // the rate is fixed until the stream stops, and with it the deadline
    poll_interval_ms = audio_out_service_interval_ms();

    btstack_run_loop_set_timer_handler(&driver_timer_sink, &driver_timer_handler_sink);
    btstack_run_loop_set_timer(&driver_timer_sink, poll_interval_ms);
    btstack_run_loop_add_timer(&driver_timer_sink);
}

static void btstack_audio_pico_sink_stop_stream(void){

    btstack_run_loop_remove_timer(&driver_timer_sink);
    audio_out_stop();
    sink_active = false;
}

static void btstack_audio_pico_sink_close(void){
    if (sink_active){
        btstack_audio_pico_sink_stop_stream();
    }
}

static const btstack_audio_sink_t btstack_audio_pico_sink = {
    .init = &btstack_audio_pico_sink_init,
    .set_volume = &btstack_audio_pico_sink_set_volume,
    .start_stream = &btstack_audio_pico_sink_start_stream,
    .stop_stream = &btstack_audio_pico_sink_stop_stream,
    .close = &btstack_audio_pico_sink_close,
};

const btstack_audio_sink_t * btstack_audio_pico_sink_get_instance(void){
    return &btstack_audio_pico_sink;
}

uint32_t btstack_audio_pico_sink_buffer_us(uint32_t sample_rate){
    return audio_out_buffer_us(sample_rate);
}

uint32_t btstack_audio_pico_sink_queued_frames(void){
    return audio_out_queued_frames();
}
