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
#include "speech.h"

#define SLOW_SPEED 25.0
#define FAST_SPEED 50.0
#define RAMP_RATE  50.0
#define STEER_DUTY 0.08

#define THETA0        0.19
#define KV_START      0.07
#define MAX_LEAN      3.0
#define KV_TI         3.0    
#define TARGET_SLEW   5.0
#define LEAN_FWD_SIGN (-1.0) 

#define LOOP_NS  1000000L
#define PRIORITY 80

atomic_bool running = 1;

static int voice_drive;
static int voice_turn;
static int voice_fast;
static const char *voice_cmd;
static int voice_cmd_count;
static int voice_announcing;
static pthread_mutex_t voice_lock = PTHREAD_MUTEX_INITIALIZER;

typedef struct
{ 
    int drive;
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
static pthread_t speech;
static int control_started = 0;
static int speech_started = 0;

static void handle_sigint(int sig)
{
    (void)sig;
    atomic_store(&running, 0);
}

static void process_command(const char *command)
{
    if (strcmp(command, "forward") == 0)
    {
        voice_drive = 1;
    }
    else if (strcmp(command, "reverse") == 0)
    {
        voice_drive = -1;
    }
    else if (strcmp(command, "left") == 0)
    {
        voice_turn = 1;
    }
    else if (strcmp(command, "right") == 0)
    {
        voice_turn = -1;
    }
    else if (strcmp(command, "fast") == 0)
    {
        voice_fast = 1;
    }
    else if (strcmp(command, "slow") == 0)
    {
        voice_fast = 0;
    }
    else if (strcmp(command, "stop") == 0)
    {
        voice_drive = 0;
        voice_turn = 0;
    }
}

static int handle_text(const char *text)
{
   const char *cmd = speech_command(text);

   printf("Recognized text: %s\n", text);
   if (cmd == NULL)
   {
    printf(" (not a command, ignored)\n");
    fflush(stdout);
    return 0;
   }

    pthread_mutex_lock(&voice_lock);
    process_command(cmd);
    voice_cmd = cmd;
    voice_cmd_count++;
    voice_announcing = 1;
    pthread_mutex_unlock(&voice_lock);

    fflush(stdout);
    speech_announce(cmd);

    pthread_mutex_lock(&voice_lock);
    voice_announcing = 0;
    pthread_mutex_unlock(&voice_lock);
    return 1;
}

static void *speech_thread(void *arg)
{
    (void)arg;

    char text[256];
    struct timespec now;
    long next_status_ms = 0;

    while (atomic_load(&running))
    {
        int r = speech_listen(text, sizeof(text));
        if (r < 0)
        {
            atomic_store(&read_error, EIO);
            break;
        }
        if (r > 0 && handle_text(text) && speech_flush() != 0)
        {
            atomic_store(&read_error, EIO);
            break;
        }

        clock_gettime(CLOCK_MONOTONIC, &now);
        long now_ms = now.tv_sec * 1000L + now.tv_nsec / 1000000L;
        if (now_ms >= next_status_ms)
        {
            telemetry_t t;
            pthread_mutex_lock(&telem_lock);
            t = telem;
            pthread_mutex_unlock(&telem_lock);

            printf("drive %+d  v_t %5.1f  v_m %5.1f  tgt %5.2f  pitch %5.2f  u %6.3f  Kv %.2f%s\n",
                   t.drive, t.target_speed, t.measured_speed, t.pitch_target,
                   t.st.pitch_deg, t.st.pid_output, t.kv, t.st.fallen ? "  FALLEN" : "");
            next_status_ms = now_ms + 1000;
        }
    }

    if (atomic_load(&read_error))
        fprintf(stderr, "Microphone lost, stopping motors\n");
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

    int drive = 0, turn = 0, fast = 0;
    const char *cmd = NULL;
    int cmd_count = 0, logged_count = 0, announcing = 0;
    double kv_now = KV_START, theta0_now = THETA0;
    double speed_integ = 0.0;          
    double pitch_target = THETA0;

    while (atomic_load(&running))
    {
        if (pthread_mutex_trylock(&voice_lock) == 0)
        {
            drive = voice_drive;
            turn = voice_turn;
            fast = voice_fast;
            cmd = voice_cmd;
            cmd_count = voice_cmd_count;
            announcing = voice_announcing;
            pthread_mutex_unlock(&voice_lock);
        }

        if (cmd_count != logged_count)
        {
            balance_loop_set_voice(cmd, announcing);
            logged_count = cmd_count;
        }
        else
            balance_loop_set_voice(NULL, announcing);

        clock_gettime(CLOCK_MONOTONIC, &now);
        double dt = (now.tv_sec - prev.tv_sec) + (now.tv_nsec - prev.tv_nsec) * 1e-9;
        prev = now;

        double speed_cmd = drive * (fast ? FAST_SPEED : SLOW_SPEED);
        double u_steer = turn * STEER_DUTY;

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
            telem.drive = drive;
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
    if (speech_started)
        pthread_join(speech, NULL);

    balance_loop_cleanup();
    encoder_cleanup();
    pwm_cleanup();
    imu_cleanup();
    munlockall();
    speech_cleanup();
    pthread_mutex_destroy(&voice_lock);
    pthread_mutex_destroy(&telem_lock);

    if (atomic_load(&read_error))
        fprintf(stderr, "read: %s (microphone lost, motors were stopped)\n",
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
    if (argc != 2)
    {
        fprintf(stderr, "Usage: %s <vosk-model-directory>\n", argv[0]);
        return EXIT_FAILURE;
    }

    signal(SIGINT, handle_sigint);
    signal(SIGTERM, handle_sigint);
    signal(SIGHUP, handle_sigint);

    printf("Loading speech model: %s\n", argv[1]);
    if (speech_init(argv[1]))
    {
        speech_cleanup();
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
    printf("Say: forward, reverse, left, right, fast, slow, stop\n");

    int rc = pthread_create(&control, NULL, control_thread, NULL);    
    if (rc != 0)
    {
        fprintf(stderr, "pthread_create (control): %s\n", strerror(rc));   
        shutdown_all();
        return EXIT_FAILURE;
    }
    control_started = 1;

    rc = pthread_create(&speech, NULL, speech_thread, NULL);        
    if (rc != 0)                                                      
    {
        fprintf(stderr, "pthread_create (speech): %s\n", strerror(rc)); 
        shutdown_all();                                              
        return EXIT_FAILURE;                                         
    }
    speech_started = 1;                                             

    g_timeout_add(100, exit_check_cb, NULL);
    gui_init(argc, argv);

    shutdown_all();
    return atomic_load(&read_error) ? EXIT_FAILURE : EXIT_SUCCESS;
}