#include <alsa/asoundlib.h>
#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "vosk_api.h"
#include "speech.h"

#define MIC_DEVICE "plughw:CARD=WMXRXU,DEV=0"
#define ANNOUNCE_FMT "espeak --stdout \"%s\" | aplay -q -D plughw:CARD=UACDemoV10,DEV=0"

#define SAMPLE_RATE 16000
#define CHANNELS 1
#define FRAMES_PER_BUFFER 4096

static const char grammar[] =
    "[\"forward\", \"reverse\", \"left\", \"right\"," 
    "\"fast\", \"slow\", \"stop\"]";

static const char *const commands[] = {
    "forward", "reverse", "left", "right", "fast", "slow", "stop"
};
#define NUM_COMMANDS (sizeof(commands) / sizeof(commands[0]))

static VoskModel *model = NULL;
static VoskRecognizer *recognizer = NULL;
static snd_pcm_t *mic = NULL;

static int configure_capture(snd_pcm_t *capture)
{
    snd_pcm_hw_params_t *hardware_params = NULL;
    unsigned int sample_rate = SAMPLE_RATE;
    int status;

    status = snd_pcm_hw_params_malloc(&hardware_params);
    if (status < 0)
    {
        fprintf(stderr, "Unable to allocate ALSA hardware parameters: %s\n",
                snd_strerror(status));
        return -1;
    }

    status = snd_pcm_hw_params_any(capture, hardware_params);
    if (status < 0)
    {
        fprintf(stderr, "Unable to initialize ALSA hardware parameters: %s\n",
                snd_strerror(status));
        goto fail;
    }

    status = snd_pcm_hw_params_set_access(capture, hardware_params,
                                       SND_PCM_ACCESS_RW_INTERLEAVED);
    if (status < 0)
    {
        fprintf(stderr, "Unable to set ALSA access mode: %s\n", snd_strerror(status));
        goto fail;
    }

    status = snd_pcm_hw_params_set_format(capture, hardware_params,
                                       SND_PCM_FORMAT_S16_LE);
    if (status < 0)
    {
        fprintf(stderr, "Unable to set ALSA sample format: %s\n",
                snd_strerror(status));
        goto fail;
    }

    status = snd_pcm_hw_params_set_rate_near(capture, hardware_params, &sample_rate, NULL);
    if (status < 0)
    {
        fprintf(stderr, "Unable to set ALSA sample rate: %s\n", 
            snd_strerror(status));
        goto fail;
    }
    if (sample_rate != SAMPLE_RATE)
    {
        fprintf(stderr, "Microphone does not support a 16 kHz sample rate\n");
        goto fail;
    }

    status = snd_pcm_hw_params_set_channels(capture, hardware_params, CHANNELS);
    if (status < 0)
    {
        fprintf(stderr, "Unable to set ALSA channel count: %s\n",
                snd_strerror(status));
        goto fail;
    }

    status = snd_pcm_hw_params(capture, hardware_params);
    if (status < 0)
    {
        fprintf(stderr, "Unable to apply ALSA hardware parameters: %s\n",
                snd_strerror(status));
        goto fail;
    }

    snd_pcm_hw_params_free(hardware_params);
    return 0;

fail:
    snd_pcm_hw_params_free(hardware_params);
    return -1;
}

static int get_result_text(const char *json, char *text, size_t text_size)
{
    const char *p = strstr(json, "\"text\"");
    size_t n = 0;

    if (p == NULL)
        return 0;
    p += strlen("\"text\"");
    while (isspace((unsigned char)*p))
        p++;
    if (*p != ':')
        return 0;
    p++;
    while (isspace((unsigned char)*p))
        p++;
    if (*p != '"')
        return 0;
    p++;

    while (*p != '\0' && *p != '"' && n + 1 < text_size)
        text[n++] = *p++;
    if (*p != '"')
        return 0;
    
    text[n] = '\0';
    return 1;
}

int speech_init(const char *model_path)
{
    model = vosk_model_new(model_path);
    if (model == NULL)
    {
        fprintf(stderr, "Unable to load Vosk model: %s\n", model_path);
        return -1;
    }

    recognizer = vosk_recognizer_new_grm(model, (float)SAMPLE_RATE, grammar);
    if (recognizer == NULL)
    {
        fprintf(stderr, "Unable to create Vosk recognizer\n");
        return -1;
    }

    int status = snd_pcm_open(&mic, MIC_DEVICE, SND_PCM_STREAM_CAPTURE, 0);
    if (status < 0)
    {
        fprintf(stderr, "Unable to open microphone %s: %s\n",
                MIC_DEVICE, snd_strerror(status));
        mic = NULL;
        return -1;
    }

    if (configure_capture(mic) != 0)
        return -1;

    status = snd_pcm_prepare(mic);
    if (status < 0)
    {
        fprintf(stderr, "Unable to prepare microphone: %s\n", snd_strerror(status));
        return -1;
    }
    return 0;
}

int speech_listen(char *text, size_t text_size)
{
    short audio_data[FRAMES_PER_BUFFER];
    snd_pcm_sframes_t frames_read = snd_pcm_readi(mic, audio_data, FRAMES_PER_BUFFER);

    if (frames_read == -EINTR)
        return 0;

    if (frames_read == -EPIPE)
    {
        fprintf(stderr, "Microphone overrun; recovering\n");
        return (snd_pcm_prepare(mic) < 0) ? -1 : 0;
    }

    if (frames_read < 0)
    {
        fprintf(stderr, "Unable to read microphone: %s\n", snd_strerror((int)frames_read));
        return -1;
    }

    if (frames_read == 0)
        return 0;

    int status = vosk_recognizer_accept_waveform(recognizer, (const char *)audio_data, (int)(frames_read * CHANNELS *sizeof(audio_data[0])));
    if (status < 0)
    {
        fprintf(stderr, "Speech recognition failed\n");
        return -1;
    }
    if (status == 1 && get_result_text(vosk_recognizer_result(recognizer), text, text_size) && text[0] != '\0')
        return 1;
    
    return 0;
}

const char *speech_command(const char *text)
{
    for (size_t i = 0; i < NUM_COMMANDS; i++)
    {
        if (strcmp(text, commands[i]) == 0)
            return commands[i];
    }
    return NULL;
}

void speech_announce(const char *command)
{
    char cmd[128];

    snprintf(cmd, sizeof(cmd), ANNOUNCE_FMT, command);
    if (system(cmd) != 0)
        fprintf(stderr, "Announcement failed for \"%s\"\n", command);
}

int speech_flush(void)
{
    snd_pcm_drop(mic);
    if (snd_pcm_prepare(mic) < 0)
        return -1;
    vosk_recognizer_reset(recognizer);
    return 0;
}

void speech_cleanup(void)
{
    if (mic != NULL)
        snd_pcm_close(mic);
    if (recognizer != NULL)
        vosk_recognizer_free(recognizer);
    if (model != NULL)
        vosk_model_free(model);
    mic = NULL;
    recognizer = NULL;
    model = NULL;
}