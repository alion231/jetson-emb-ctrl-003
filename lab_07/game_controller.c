/* 
* Bob Turney
* compile command
*          $ gcc -o game_controller game_controller.c
*/

#define _GNU_SOURCE

#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <fcntl.h>
#include <linux/input.h>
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
#include <poll.h>         
#include <sys/ioctl.h>
#include "pwm.h"
#include "speed_control.h"
#include "encoder.h"
#include "imu.h"
#include "balance_loop.h"
#include "gui.h"

#define CONTROLLER_DEVICE "/dev/input/event16"
#define CONTROLLER_NAME   "Pro Controller"

#define PAD_MODE BTN_X
#define PAD_STOP BTN_B
#define PAD_EXIT BTN_START

#define PAD_KV_DOWN BTN_A
#define PAD_KV_UP   BTN_Y
#define PAD_TRIM_DN BTN_TL
#define PAD_TRIM_UP BTN_TR

#define SLOW_SPEED 25.0
#define FAST_SPEED 50.0
#define RAMP_RATE  50.0
#define STEER_DUTY 0.08

#define THETA0        0.19
#define KV_START      0.07
#define KV_STEP       0.01
#define TRIM_STEP     0.05
#define MAX_LEAN      3.0
#define KV_TI         3.0    
#define TARGET_SLEW   5.0
#define LEAN_FWD_SIGN (-1.0) 

#define LOOP_NS  1000000L
#define PRIORITY 80

atomic_bool running = 1;

static int dpad_up, dpad_down, dpad_left, dpad_right;
static int hat_x, hat_y;
static int mode;
static int stopped;
static int quit;
static double kv = KV_START;
static double theta0 = THETA0;
static pthread_mutex_t pad_lock = PTHREAD_MUTEX_INITIALIZER;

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

static int fd = -1;
static atomic_int read_error = 0;
static pthread_t control;
static pthread_t gamepad;
static int control_started = 0;
static int gamepad_started = 0;

static const char *button_name(unsigned short code)
{
    switch(code)
    {
        case BTN_A:        return "A";
        case BTN_B:        return "B";
        case BTN_X:        return "X";
        case BTN_Y:        return "Y";

        case BTN_TL:       return "LEFT_BUMPER";
        case BTN_TR:       return "RIGHT_BUMPER";

        case BTN_TL2:      return "LEFT_TRIGGER";
        case BTN_TR2:      return "RIGHT_TRIGGER";

        case BTN_SELECT:   return "SELECT";
        case BTN_START:    return "START";
        case BTN_MODE:     return "HOME";

        case BTN_THUMBL:   return "LEFT_STICK_BUTTON";
        case BTN_THUMBR:   return "RIGHT_STICK_BUTTON";

        case BTN_DPAD_UP:     return "DPAD_UP";
        case BTN_DPAD_DOWN:   return "DPAD_DOWN";
        case BTN_DPAD_LEFT:   return "DPAD_LEFT";
        case BTN_DPAD_RIGHT:  return "DPAD_RIGHT";

        default:
            return "UNKNOWN_BUTTON";
    }
}

static void handle_sigint(int sig)
{
    (void)sig;
    atomic_store(&running, 0);
}

static void resume_if_stopped(void)
{
    if (stopped)
    {
        stopped = 0;
        printf("Resumed\n");
    }
}

static void handle_button(unsigned short code, int value)
{
    int pressed = (value == 1);

    if (value == 2)
        return;

    switch (code)
    {
        case BTN_DPAD_UP:    dpad_up    = pressed; break;
        case BTN_DPAD_DOWN:  dpad_down  = pressed; break;
        case BTN_DPAD_LEFT:  dpad_left  = pressed; break;
        case BTN_DPAD_RIGHT: dpad_right = pressed; break;

        case PAD_MODE:
            if (pressed)
            {
                mode = !mode;
                printf("Mode: %s\n", mode ? "fast" : "slow");
            }
            return;

        case PAD_STOP:
            if (pressed && !stopped)
            {
                stopped = 1;
                printf("Stopped\n");
            }
            return;

        case PAD_EXIT:
            if (pressed)
                quit = 1;
            return;

        case PAD_KV_UP:
        case PAD_KV_DOWN:
            if (pressed)
            {
                kv += (code == PAD_KV_UP) ? KV_STEP : -KV_STEP;
                if (kv < 1e-9)
                    kv = 0.0;
                printf("Kv = %.3f\n", kv);
            }
            return;

        case PAD_TRIM_UP:
        case PAD_TRIM_DN:
            if (pressed)
            {
                theta0 += (code == PAD_TRIM_UP) ? TRIM_STEP : -TRIM_STEP;
                printf("theta0 = %.2f deg\n", theta0);
            }
            return;

        default:
            return;
    }
    if (pressed)
        resume_if_stopped();
}

static void handle_axis(unsigned short code, int value)
{
    if (code != ABS_HAT0X && code != ABS_HAT0Y)
        return;

    int v = (value > 0) - (value < 0);
    int *hat = (code == ABS_HAT0X) ? &hat_x : &hat_y;

    if (v != 0 && v != *hat)
        resume_if_stopped();
    *hat = v;
}

static int open_controller(char *path, size_t len)
{
    for (int i = 0; i < 32; i++)
    {
        char name[256] = "";
        snprintf(path, len, "/dev/input/event%d", i);
        int f = open(path, O_RDONLY | O_NONBLOCK);
        if (f < 0)
            continue;
        if (ioctl(f, EVIOCGNAME(sizeof(name)), name) >= 0 &&
            strstr(name, CONTROLLER_NAME) != NULL &&
            strstr(name, "IMU") == NULL)
            return f;
        close(f);
    }
    return -1;
}

static void *gamepad_thread(void *arg)
{
    (void)arg;

    struct pollfd pfd = { .fd = fd, .events = POLLIN };
    struct input_event ev;
    struct timespec now;
    long next_status_ms = 0;

    while (atomic_load(&running))
    {
        int r = poll(&pfd, 1, 100);   

        if (r < 0 && errno != EINTR)
        {
            atomic_store(&read_error, errno);
            break;
        }
        if (r > 0 && (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)))
        {
            atomic_store(&read_error, ENODEV);  
            break;
        }

        while (r > 0)
        {
            ssize_t bytes = read(fd, &ev, sizeof(ev));

            if (bytes < 0)
            {
                if (errno != EAGAIN && errno != EINTR)
                    atomic_store(&read_error, errno);
                break;
            }

            if (bytes == 0)
            {
                atomic_store(&read_error, ENODEV);     
                break;
            }

            if (bytes != sizeof(ev))
                break;

            if (ev.type == EV_SYN && ev.code == SYN_DROPPED)
            {
                pthread_mutex_lock(&pad_lock);       
                dpad_up = dpad_down = dpad_left = dpad_right = 0;
                hat_x = hat_y = 0;
                pthread_mutex_unlock(&pad_lock);      
            }

            if (ev.type == EV_KEY)
            {
                const char *name = button_name(ev.code);

                if (ev.value == 1)
                {
                    printf("BUTTON PRESSED  : %s (code=%u)\n",
                        name, ev.code);
                    fflush(stdout);
                }
                else if (ev.value == 0)
                {
                    printf("BUTTON RELEASED : %s (code=%u)\n",
                        name, ev.code);
                    fflush(stdout);
                }
                pthread_mutex_lock(&pad_lock);          
                handle_button(ev.code, ev.value);
                pthread_mutex_unlock(&pad_lock);       
            }

            if (ev.type == EV_ABS)
            {
                if (ev.code == ABS_HAT0X || ev.code == ABS_HAT0Y)   
                {
                    printf("AXIS %u VALUE %d\n",
                        ev.code,
                        ev.value);
                    fflush(stdout);
                }

                pthread_mutex_lock(&pad_lock);         
                handle_axis(ev.code, ev.value);
                pthread_mutex_unlock(&pad_lock);       
            }
        }

        if (atomic_load(&read_error) || quit)
            break;

       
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
            next_status_ms = now_ms + 500;
        }
    }

    if (atomic_load(&read_error))
        fprintf(stderr, "Controller lost, stopping motors\n");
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

    int drive = 0, turn = 0, fast = 0, stop = 0;
    double kv_now = KV_START, theta0_now = THETA0;
    double speed_integ = 0.0;          
    double pitch_target = THETA0;

    while (atomic_load(&running))
    {
        if (pthread_mutex_trylock(&pad_lock) == 0)
        {
            drive = (dpad_up || hat_y < 0) - (dpad_down || hat_y > 0);
            turn = (dpad_left || hat_x < 0) - (dpad_right || hat_x > 0);
            fast = mode;
            stop = stopped;
            kv_now = kv;
            theta0_now = theta0;
            pthread_mutex_unlock(&pad_lock);
        }

        clock_gettime(CLOCK_MONOTONIC, &now);
        double dt = (now.tv_sec - prev.tv_sec) + (now.tv_nsec - prev.tv_nsec) * 1e-9;
        prev = now;

        double speed_cmd = 0.0, u_steer = 0.0;
        if (!stop)                            
        {
            speed_cmd = drive * (fast ? FAST_SPEED : SLOW_SPEED);  
            u_steer = turn * STEER_DUTY;
        }

        double ramp = RAMP_RATE * dt;                                
        if (stop)                                                    
            target_speed = 0.0;
        else if (target_speed < speed_cmd - ramp)  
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
    if (gamepad_started)
        pthread_join(gamepad, NULL);

    balance_loop_cleanup();
    encoder_cleanup();
    pwm_cleanup();
    imu_cleanup();
    munlockall();
    close(fd);
    pthread_mutex_destroy(&pad_lock);
    pthread_mutex_destroy(&telem_lock);

    if (atomic_load(&read_error))
        fprintf(stderr, "read: %s (controller lost, motors were stopped)\n",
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
    char pad_path[64];                                    
    fd = open_controller(pad_path, sizeof(pad_path));     
    if (fd < 0)                                           
    {
        snprintf(pad_path, sizeof(pad_path), "%s", CONTROLLER_DEVICE);
        fd = open(pad_path, O_RDONLY | O_NONBLOCK);
    }

    if (fd < 0)
    {
        perror("open");
        return EXIT_FAILURE;
    }

    printf("Monitoring controller: %s\n", pad_path);      
    printf("Press buttons on the controller...\n\n");

    signal(SIGINT, handle_sigint);
    signal(SIGTERM, handle_sigint);
    signal(SIGHUP, handle_sigint);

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

    printf("theta0 %.2f deg, Kv %.3f (A/Y change Kv, bumpers change theta0)\n", theta0, kv);

    int rc = pthread_create(&control, NULL, control_thread, NULL);    
    if (rc != 0)
    {
        fprintf(stderr, "pthread_create (control): %s\n", strerror(rc));   
        shutdown_all();
        return EXIT_FAILURE;
    }
    control_started = 1;

    rc = pthread_create(&gamepad, NULL, gamepad_thread, NULL);        
    if (rc != 0)                                                      
    {
        fprintf(stderr, "pthread_create (gamepad): %s\n", strerror(rc)); 
        shutdown_all();                                              
        return EXIT_FAILURE;                                         
    }
    gamepad_started = 1;                                             

    g_timeout_add(100, exit_check_cb, NULL);
    gui_init(argc, argv);

    shutdown_all();
    return atomic_load(&read_error) ? EXIT_FAILURE : EXIT_SUCCESS;
}