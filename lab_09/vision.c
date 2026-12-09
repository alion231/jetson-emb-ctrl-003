/*
 * vision.c
 *
 * Jetson Orin Nano + IMX219
 *
 * Camera color detection for the robot, built from
 * tests/simple_camera_process_red_green.c
 *
 * Features:
 *   - Live color video
 *   - Red and green object detection
 *   - Percentage of red and green pixels
 *   - Full RGB frame buffer
 *   - Fixed exposure/gain
 *   - Latest percentages passed to the vision thread
 */

#include <gst/gst.h>
#include <gst/app/gstappsink.h>

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#include <errno.h>
#include <pthread.h>
#include "vision.h"

#define WIDTH  960
#define HEIGHT 540

static uint8_t *pixel_buffer = NULL;
static size_t buffer_size = 0;

static GstElement *pipeline = NULL;
static GstElement *sink = NULL;

static double frame_red_percent = 0.0;
static double frame_green_percent = 0.0;
static int new_frame = 0;
static int camera_error = 0;
static pthread_mutex_t frame_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t frame_ready = PTHREAD_COND_INITIALIZER;

/****************************************************************/
/* Red/Green Detection Callback                                 */
/****************************************************************/
static GstFlowReturn new_sample(
    GstAppSink *appsink,
    gpointer user_data)
{
    (void)user_data;

    GstSample *sample;
    GstBuffer *buffer;
    GstMapInfo map;

    sample = gst_app_sink_pull_sample(appsink);

    if (!sample)
        return GST_FLOW_ERROR;

    buffer = gst_sample_get_buffer(sample);

    if (!gst_buffer_map(buffer,
                        &map,
                        GST_MAP_READ))
    {
        gst_sample_unref(sample);
        return GST_FLOW_ERROR;
    }

    if (pixel_buffer == NULL)
    {
        pixel_buffer = malloc(map.size);

        if (!pixel_buffer)
        {
            gst_buffer_unmap(buffer, &map);
            gst_sample_unref(sample);
            return GST_FLOW_ERROR;
        }

        buffer_size = map.size;

        printf("Allocated RGB buffer: %zu bytes\n",
               buffer_size);
    }

    memcpy(pixel_buffer,
           map.data,
           map.size);

    size_t pixels = map.size / 3;

    size_t red_count = 0;
    size_t green_count = 0;

    for (size_t i = 0; i < pixels; i++)
    {
        uint8_t r = pixel_buffer[3 * i + 0];
        uint8_t g = pixel_buffer[3 * i + 1];
        uint8_t b = pixel_buffer[3 * i + 2];

        /*
         * Red pixel test
         */
        if (r > 150 &&
            r > (1.5 * g) &&
            r > (1.5 * b))
        {
            red_count++;
        }

        /*
         * Green pixel test
         */
        if (g > 150 &&
            g > (1.5 * r) &&
            g > (1.5 * b))
        {
            green_count++;
        }
    }

    double red_percent =
        100.0 *
        (double)red_count /
        (double)pixels;

    double green_percent =
        100.0 *
        (double)green_count /
        (double)pixels;

    /*
     * Hand the results to the vision thread
     */
    pthread_mutex_lock(&frame_lock);
    frame_red_percent = red_percent;
    frame_green_percent = green_percent;
    new_frame = 1;
    pthread_cond_signal(&frame_ready);
    pthread_mutex_unlock(&frame_lock);

    gst_buffer_unmap(buffer, &map);
    gst_sample_unref(sample);

    return GST_FLOW_OK;
}

/****************************************************************/
/* Bus Callback                                                 */
/****************************************************************/
static gboolean bus_call(
    GstBus *bus,
    GstMessage *msg,
    gpointer data)
{
    (void)bus;
    (void)data;

    switch (GST_MESSAGE_TYPE(msg))
    {
        case GST_MESSAGE_EOS:
            fprintf(stderr, "\nCamera stream ended\n");

            pthread_mutex_lock(&frame_lock);
            camera_error = 1;
            pthread_cond_signal(&frame_ready);
            pthread_mutex_unlock(&frame_lock);
            break;

        case GST_MESSAGE_ERROR:
        {
            GError *error = NULL;
            gchar *debug = NULL;

            gst_message_parse_error(
                msg,
                &error,
                &debug);

            fprintf(stderr,
                    "\nERROR: %s\n",
                    error->message);

            if (debug)
            {
                fprintf(stderr,
                        "\nDEBUG INFO:\n%s\n",
                        debug);
            }

            g_error_free(error);
            g_free(debug);

            pthread_mutex_lock(&frame_lock);
            camera_error = 1;
            pthread_cond_signal(&frame_ready);
            pthread_mutex_unlock(&frame_lock);
            break;
        }

        default:
            break;
    }

    return TRUE;
}

/****************************************************************/
/* Start Camera                                                 */
/****************************************************************/
int vision_init(void)
{
    GstBus *bus;
    GError *err = NULL;

    gst_init(NULL, NULL);

    const char *pipeline_str =
        "nvarguscamerasrc "
        "sensor-id=1 "
        "wbmode=0 "
        "exposuretimerange=\"10000000 10000000\" "
        "gainrange=\"1 1\" ! "

        "video/x-raw(memory:NVMM),"
        "width=1920,"
        "height=1080,"
        "framerate=30/1 ! "

        "tee name=t "

        /* Color display branch */
        "t. ! queue ! "
        "nvvidconv ! "
        "video/x-raw(memory:NVMM),"
        "width=960,"
        "height=540 ! "
        "nv3dsink sync=false "

        /* RGB processing branch */
        "t. ! queue ! "
        "nvvidconv ! "
        "video/x-raw,"
        "width=960,"
        "height=540,"
        "format=BGRx ! "
        "videoconvert ! "
        "video/x-raw,format=RGB ! "
        "appsink "
        "name=sink "
        "emit-signals=true "
        "max-buffers=1 "
        "drop=true";

    pipeline =
        gst_parse_launch(
            pipeline_str,
            &err);

    if (err)
    {
        fprintf(stderr,
                "Pipeline Parse Error: %s\n",
                err->message);

        g_error_free(err);
        return 1;
    }

    if (!pipeline)
    {
        fprintf(stderr,
                "Failed to create pipeline\n");
        return 1;
    }

    sink =
        gst_bin_get_by_name(
            GST_BIN(pipeline),
            "sink");

    if (!sink)
    {
        fprintf(stderr,
                "Could not find appsink\n");
        return 1;
    }

    g_signal_connect(
        sink,
        "new-sample",
        G_CALLBACK(new_sample),
        NULL);

    /* Bus messages are handled by the GUI main loop */
    bus = gst_element_get_bus(pipeline);

    gst_bus_add_watch(
        bus,
        bus_call,
        NULL);

    gst_object_unref(bus);

    printf("Starting camera...\n");

    gst_element_set_state(
        pipeline,
        GST_STATE_PLAYING);

    return 0;
}

/****************************************************************/
/* Wait for Next Frame                                          */
/*   returns 1 = new frame, 0 = no frame yet, -1 = camera error */
/****************************************************************/
int vision_read(double *red_percent, double *green_percent)
{
    struct timespec until;
    int r;

    /* Wait at most 100 ms so the thread can still exit */
    clock_gettime(CLOCK_REALTIME, &until);
    until.tv_nsec += 100000000L;
    if (until.tv_nsec >= 1000000000L)
    {
        until.tv_sec += 1;
        until.tv_nsec -= 1000000000L;
    }

    pthread_mutex_lock(&frame_lock);

    while (!new_frame && !camera_error)
    {
        if (pthread_cond_timedwait(&frame_ready, &frame_lock, &until) == ETIMEDOUT)
            break;
    }

    if (camera_error)
    {
        r = -1;
    }
    else if (new_frame)
    {
        *red_percent = frame_red_percent;
        *green_percent = frame_green_percent;
        new_frame = 0;
        r = 1;
    }
    else
    {
        r = 0;
    }

    pthread_mutex_unlock(&frame_lock);
    return r;
}

/****************************************************************/
/* Stop Camera                                                  */
/****************************************************************/
void vision_cleanup(void)
{
    if (pipeline)
    {
        gst_element_set_state(
            pipeline,
            GST_STATE_NULL);
    }

    if (pixel_buffer)
    {
        free(pixel_buffer);
        pixel_buffer = NULL;
    }

    if (sink)
    {
        gst_object_unref(sink);
        sink = NULL;
    }

    if (pipeline)
    {
        gst_object_unref(pipeline);
        pipeline = NULL;
    }
}