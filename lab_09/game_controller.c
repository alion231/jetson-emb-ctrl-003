/* 
* Bob Turney
* compile command
*          $ gcc -o game_controller game_controller.c
*/

#define _GNU_SOURCE

#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <errno.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <signal.h>
#include <sched.h>
#include <sys/mman.h>
#include <stdatomic.h>
#include <pthread.h>
#include <glib.h>        
#include "pwm.h"
#include "speed_control.h"
#include "encoder.h"
#include "imu.h"
#include "balance_loop.h"
#include "gui.h"
#include "vision.h"

#define SLOW_SPEED 25.0
#define RAMP_RATE  50.0

#define DETECT_THRESHOLD 30.0 

#define THETA0        0.19
#define KV_START      0.07
#define MAX_LEAN      3.0
#define KV_TI         3.0    
#define TARGET_SLEW   5.0
#define LEAN_FWD_SIGN (-1.0) 

#define LOOP_NS  1000000L
#define PRIORITY 80

atomic_bool running = 1;

typedef struct
{
    double target_speed;
    double target_turn;
} robot_state_t;

static robot_state_t color_state;
static double color_red_percent;
static double color_green_percent;
static const char *color_detected = "none";
static pthread_mutex_t color_lock = PTHREAD_MUTEX_INITIALIZER;

typedef struct
{ 
    double target_speed;
    double measured_speed;
    double pitch_target;
    double kv;
    balance_status_t st;
} telemetry_t;
static telemetry_t telem;
static pthread_mutex_t telem_lock = PTHREAD_MUTEX_INITIALIZER;

static atomic_int read_error = 0;
static pthread_t control;
static pthread_t vision;
static int control_started = 0;
static int vision_started = 0;

static void handle_sigint(int sig)
{
    (void)sig;
    atomic_store(&running, 0);
}

static void process_color(
    int green_detected,
    int red_detected,
    robot_state_t *state)
{
    if (green_detected)
    {
        state->target_speed = SLOW_SPEED;
    }
    else if (red_detected)
    {
        state->target_speed = 0.0;
        state->target_turn = 0.0;
    }
}

static void handle_color(double red_percent, double green_percent)
{
    int red_detected = red_percent > DETECT_THRESHOLD;
    int green_detected = green_percent > DETECT_THRESHOLD;
    const char *color = "none";

    if (red_detected && green_detected)
    {
        color = "invalid";
        red_detected = 0;
        green_detected = 0;
    }
    else if (green_detected)
    {
        color = "green";
    }
    else if (red_detected)
    {
        color = "red";
    }

    pthread_mutex_lock(&color_lock);
    process_color(green_detected, red_detected, &color_state);
    color_red_percent = red_percent;
    color_green_percent = green_percent;
    color_detected = color;
    pthread_mutex_unlock(&color_lock);
}

static void *vision_thread(void *arg)
{
    (void)arg;
    
    double red_percent = 0.0;
    double green_percent = 0.0;
    struct timespec now;
    long next_status_ms = 0;

    while (atomic_load(&running))
    {
        int r = vision_read(&red_percent, &green_percent);
        if (r < 0)
        {
            atomic_store(&read_error, EIO);
            break;
        }
        if (r > 0)
            handle_color(red_percent, green_percent);

        clock_gettime(CLOCK_MONOTONIC, &now);
        long now_ms = now.tv_sec * 1000 + now.tv_nsec / 1000000;
        if (now_ms >= next_status_ms)
        {
            telemetry_t t;
            pthread_mutex_lock(&telem_lock);
            t = telem;
            pthread_mutex_unlock(&telem_lock);

            printf("RED=%5.1f%% GREEN=%5.1f%%  v_t %5.1f v_m %5.1f  tgt %5.2f pitch %5.2f u %6.3f Kv %.2f%s",
                    red_percent, green_percent, t.target_speed, t.measured_speed, t.pitch_target,
                    t.st.pitch_deg, t.st.pid_output, t.kv, t.st.fallen ? " FALLEN" : "");
            
            if (red_percent > DETECT_THRESHOLD)
            {
                printf("   RED DETECTED");
            }

            if (green_percent > DETECT_THRESHOLD)
            {
                printf("   GREEN DETECTED");
            }

            printf("\n");
            fflush(stdout);
            next_status_ms = now_ms + 1000;     
        }
    }

    if (atomic_load(&read_error))
        fprintf(stderr, "Camera lost, stopping motors\n");
    atomic_store(&running, 0);
    return NULL;
}

static void *control_thread(void *arg)
{
    (void)arg;

    if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1)
    {
        perror("mlockall failed");
        atomic_store(&running, 0);
        return NULL;
    }
    struct sched_param param;
    memset(&param, 0, sizeof(param));
    param.sched_priority = PRIORITY;
    if (sched_setscheduler(0, SCHED_FIFO, &param) == -1)
    {
        perror("sched_setscheduler failed");
        atomic_store(&running, 0);
        return NULL;
    }

    struct timespec start, next, now, prev;
    clock_gettime(CLOCK_MONOTONIC, &start);
    next = start;
    prev = start;
    double target_speed = 0.0;
    unsigned int loop_count = 0;
    int fallen_count = 0;

  
    robot_state_t state = {0.0, 0.0};
    double red_percent = 0.0, green_percent = 0.0;
    const char *color = "none";
    double kv_now = KV_START, theta0_now = THETA0;
    double speed_integ = 0.0;          
    double pitch_target = THETA0;

    while (atomic_load(&running))
    {
        if (pthread_mutex_trylock(&color_lock) == 0)
        {
            state = color_state;
            red_percent = color_red_percent;
            green_percent = color_green_percent;
            color = color_detected;
            pthread_mutex_unlock(&color_lock);
        }

        balance_loop_set_vision(red_percent, green_percent, color);

        clock_gettime(CLOCK_MONOTONIC, &now);
        double dt = (now.tv_sec - prev.tv_sec) + (now.tv_nsec - prev.tv_nsec) * 1e-9;
        prev = now;

        double speed_cmd = state.target_speed;
        double u_steer = state.target_turn;

        double ramp = RAMP_RATE * dt;                                
        if (target_speed < speed_cmd - ramp)                                                    
            target_speed += ramp;
        else if (target_speed > speed_cmd + ramp)  
            target_speed -= ramp;
        else
            target_speed = speed_cmd;

        double measured_speed = speed_control_vehicle(dt);

         double v_err = target_speed - measured_speed;              
        if (kv_now > 0.0)                                          
        {                                                          
            speed_integ += v_err * dt / KV_TI;                     
            double lim = MAX_LEAN / kv_now;                        
            if (speed_integ > lim)                                 
                speed_integ = lim;                                 
            else if (speed_integ < -lim)                           
                speed_integ = -lim;                                
        }                                                          
        else                                                       
            speed_integ = 0.0;

        double lean = kv_now * (v_err + speed_integ);   
        if (lean > MAX_LEAN)
            lean = MAX_LEAN;
        else if (lean < -MAX_LEAN)
            lean = -MAX_LEAN;
        double tgt = theta0_now + LEAN_FWD_SIGN * lean;

        double slew = TARGET_SLEW * dt;                            
        if (pitch_target < tgt - slew)                             
            pitch_target += slew;                                  
        else if (pitch_target > tgt + slew)                        
            pitch_target -= slew;                                  
        else                                                       
            pitch_target = tgt;

        balance_loop_set_command(pitch_target, u_steer, target_speed, measured_speed);
        balance_loop_step(loop_count++);

        balance_status_t st;
        balance_loop_get_status(&st);
        fallen_count = st.fallen ? fallen_count + 1 : 0;
        if (fallen_count > 200)
        {                                                          
            target_speed = 0.0;
            speed_integ = 0.0;                                     
            pitch_target = theta0_now;                             
        }      

        if (pthread_mutex_trylock(&telem_lock) == 0)
        {
            telem.target_speed = target_speed;
            telem.measured_speed = measured_speed;
            telem.pitch_target = pitch_target;
            telem.kv = kv_now;
            telem.st = st;
            pthread_mutex_unlock(&telem_lock);
        }

        next.tv_nsec += LOOP_NS;
        if (next.tv_nsec >= 1000000000L)
        {
            next.tv_sec += 1;
            next.tv_nsec -= 1000000000L;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
    }

    pwm_set_duty(0, 0.0f);
    pwm_set_duty(1, 0.0f);
    atomic_store(&running, 0);
    return NULL;
}

static void shutdown_all(void)
{
    static int done = 0;
    if (done)
        return;
    done = 1;

    atomic_store(&running, 0);
    if (control_started)
        pthread_join(control, NULL);
    if (vision_started)
        pthread_join(vision, NULL);

    balance_loop_cleanup();
    encoder_cleanup();
    pwm_cleanup();
    imu_cleanup();
    munlockall();
    vision_cleanup();
    pthread_mutex_destroy(&color_lock);
    pthread_mutex_destroy(&telem_lock);

    if (atomic_load(&read_error))
        fprintf(stderr, "read: %s (camera lost, motors were stopped)\n",
            strerror(atomic_load(&read_error)));
}

static gboolean exit_check_cb(gpointer user_data)
{
    (void)user_data;
    if (atomic_load(&running))
        return G_SOURCE_CONTINUE;

    shutdown_all();
    exit(atomic_load(&read_error) ? EXIT_FAILURE : EXIT_SUCCESS); 
}

int main(int argc, char *argv[])
{
    signal(SIGINT, handle_sigint);
    signal(SIGTERM, handle_sigint);
    signal(SIGHUP, handle_sigint);

    if (vision_init())
    {
        vision_cleanup();
        return EXIT_FAILURE;
    }
    if (imu_init())
    {
        fprintf(stderr, "Failed to initialize IMU\n");
        return EXIT_FAILURE;
    }
    if (encoder_init())
    {
        fprintf(stderr, "Failed to initialize encoders\n");
        return EXIT_FAILURE;
    }
    if (pwm_init())
    {
        fprintf(stderr, "Failed to initialize PWM\n");
        return EXIT_FAILURE;
    }
    balance_loop_init();
    speed_control_vehicle_reset();

    printf("theta0 %.2f deg, Kv %.3f\n", THETA0, KV_START);
    printf("Show a green card to go forward, red card to stop (threshold %.0f%%)\n", DETECT_THRESHOLD);

    int rc = pthread_create(&control, NULL, control_thread, NULL);    
    if (rc != 0)
    {
        fprintf(stderr, "pthread_create (control): %s\n", strerror(rc));   
        shutdown_all();
        return EXIT_FAILURE;
    }
    control_started = 1;

    rc = pthread_create(&vision, NULL, vision_thread, NULL);        
    if (rc != 0)                                                      
    {
        fprintf(stderr, "pthread_create (vision): %s\n", strerror(rc)); 
        shutdown_all();                                              
        return EXIT_FAILURE;                                         
    }
    vision_started = 1;                                             

    g_timeout_add(100, exit_check_cb, NULL);
    gui_init(argc, argv);

    shutdown_all();
    return atomic_load(&read_error) ? EXIT_FAILURE : EXIT_SUCCESS;
}