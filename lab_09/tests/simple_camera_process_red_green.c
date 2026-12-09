/*
 * simple_camera_process_red_green.c
 *
 * Jetson Orin Nano + IMX219
 *
 * Features:
 *   - Live color video
 *   - Red and green object detection
 *   - Average R,G,B values
 *   - Percentage of red and green pixels
 *   - Full RGB frame buffer
 *   - Fixed exposure/gain
 *   - Prints once per second
 *
 * Build:
 *
 * gcc -O2 -Wall simple_camera_process_red_green.c \
 *     -o simple_camera_process_red_green \
 *     $(pkg-config --cflags --libs gstreamer-1.0 gstreamer-app-1.0)
 */

#include <gst/gst.h>
#include <gst/app/gstappsink.h>

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <time.h>

#define WIDTH   960
#define HEIGHT  540

/* RGB framebuffer */
static uint8_t *pixel_buffer = NULL;
static size_t buffer_size = 0;

static time_t last_print = 0;

/****************************************************************/
/* Red/Green Detection Callback                                 */
/****************************************************************/
static GstFlowReturn new_sample(
    GstAppSink *appsink,
    gpointer user_data)
{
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

    uint64_t rsum = 0;
    uint64_t gsum = 0;
    uint64_t bsum = 0;

    size_t red_count = 0;
    size_t green_count = 0;

    for (size_t i = 0; i < pixels; i++)
    {
        uint8_t r = pixel_buffer[3 * i + 0];
        uint8_t g = pixel_buffer[3 * i + 1];
        uint8_t b = pixel_buffer[3 * i + 2];

        rsum += r;
        gsum += g;
        bsum += b;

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

    double ravg =
        (double)rsum / (double)pixels;

    double gavg =
        (double)gsum / (double)pixels;

    double bavg =
        (double)bsum / (double)pixels;

    double red_percent =
        100.0 *
        (double)red_count /
        (double)pixels;

    double green_percent =
        100.0 *
        (double)green_count /
        (double)pixels;

    time_t now = time(NULL);

    if (now != last_print)
    {
        last_print = now;

        printf(
            "R=%6.1f  G=%6.1f  B=%6.1f  RED=%5.1f%%  GREEN=%5.1f%%",
            ravg,
            gavg,
            bavg,
            red_percent,
            green_percent);

        if (red_percent > 30.0)
        {
            printf("   RED DETECTED");
        }

        if (green_percent > 30.0)
        {
            printf("   GREEN DETECTED");
        }

        printf("\n");
        fflush(stdout);
    }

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
    GMainLoop *loop = (GMainLoop *)data;

    switch (GST_MESSAGE_TYPE(msg))
    {
        case GST_MESSAGE_EOS:
            g_main_loop_quit(loop);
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

            g_main_loop_quit(loop);
            break;
        }

        default:
            break;
    }

    return TRUE;
}

/****************************************************************/
/* Main                                                         */
/****************************************************************/
int main(void)
{
    GstElement *pipeline;
    GstElement *sink;
    GstBus *bus;
    GMainLoop *loop;
    GError *err = NULL;

    gst_init(NULL, NULL);

    loop = g_main_loop_new(NULL, FALSE);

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

        gst_object_unref(pipeline);
        return 1;
    }

    g_signal_connect(
        sink,
        "new-sample",
        G_CALLBACK(new_sample),
        NULL);

    bus = gst_element_get_bus(pipeline);

    gst_bus_add_watch(
        bus,
        bus_call,
        loop);

    gst_object_unref(bus);

    printf("\n");
    printf("Starting camera...\n");
    printf("Color video should appear.\n");
    printf("Red and green detection active.\n");
    printf("Statistics update once per second.\n");
    printf("\n");
    printf("Present a large red or green object to the camera.\n");
    printf("When RED %% or GREEN %% rises above 30%%,\n");
    printf("the program will report RED DETECTED or GREEN DETECTED.\n");
    printf("\n");

    gst_element_set_state(
        pipeline,
        GST_STATE_PLAYING);

    g_main_loop_run(loop);

    gst_element_set_state(
        pipeline,
        GST_STATE_NULL);

    if (pixel_buffer)
    {
        free(pixel_buffer);
        pixel_buffer = NULL;
    }

    gst_object_unref(sink);
    gst_object_unref(pipeline);
    g_main_loop_unref(loop);

    return 0;
}