#include <stdio.h>
#include <math.h>
#include <stdatomic.h>
#include <time.h>

#include "imu.h"
#include "encoder.h"
#include "pwm.h"
#include "balance_loop.h"

#define MAX_DUTY 0.75f
#define D_TAU 0.015
#define SPEED_FF 0.008

#define USE_DEADBAND 1
#define DEADBAND 0.03
#define DB_FADE 0.01

_Atomic double g_pitch_deg;
_Atomic double g_motor_rpm[2];
_Atomic double g_kp;
_Atomic double g_ki;
_Atomic double g_kd;

static double kp = 0.1;
static double ki = 0.1;
static double kd = 0.004;

static double integral = 0.0;
static double derivative = 0.0;

static double tilt_rate = 0.0;
static double last_tilt = 0.0;
static double last_tilt_t = 0.0;
static int have_tilt = 0;
static double last_step_t = 0.0;

static double cmd_pitch_target = 1.7;
static double cmd_u_steer = 0.0;
static double cmd_target_speed = 0.0;
static double cmd_measured_speed = 0.0;
static balance_status_t last_status;

static FILE *log_file = NULL;
static double log_t0 = 0.0;
static long next_log_ms = 20;
static double log_red_percent = 0.0;
static double log_green_percent = 0.0;
static const char *log_color = "none";

static double now_s(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

void balance_loop_set_command(double pitch_target_deg, double u_steer, double target_speed, double measured_speed)
{
    cmd_pitch_target = pitch_target_deg;
    cmd_u_steer = u_steer;
    cmd_target_speed = target_speed;
    cmd_measured_speed = measured_speed;
}

void balance_loop_get_status(balance_status_t *status)
{
    if (status != NULL) {
        *status = last_status;
    }
}

void balance_loop_set_vision(double red_percent, double green_percent, const char *detected_color)
{
    log_red_percent = red_percent;
    log_green_percent = green_percent;
    if (detected_color != NULL)
        log_color = detected_color;
}

static double deadband_comp(double u)
{
    if (!USE_DEADBAND || u == 0.0) {
        return u;
    }
    double fade = fmin(fabs(u) / DB_FADE, 1.0);
    return u + (u > 0.0 ? DEADBAND : -DEADBAND) * fade;
}

void balance_loop_set_gains(double new_kp, double new_ki, double new_kd)
{
    kp = new_kp;
    ki = new_ki;
    kd = new_kd;

    atomic_store(&g_kp, kp);
    atomic_store(&g_ki, ki);
    atomic_store(&g_kd, kd);
}

void balance_loop_init(void)
{
    integral = 0.0;
    have_tilt = 0;                 
    tilt_rate = 0.0;               
    last_step_t = now_s();

    atomic_store(&g_kp, kp);
    atomic_store(&g_ki, ki);
    atomic_store(&g_kd, kd);

    char name[64];
    time_t now = time(NULL);
    strftime(name, sizeof(name), "log_%Y%m%d_%H%M%S.csv", localtime(&now));
    log_file = fopen(name, "w");
    if (log_file != NULL) {
        fprintf(log_file, "time_ms,red_percent,green_percent,detected_color,target_speed,target_turn,"
                          "pitch_deg,pitch_target_deg,left_pwm,right_pwm,"
                          "measured_speed,error_deg,pid_output,kp,ki,kd\n");
        printf("Logging to %s\n", name);
    }
    printf("Starting gains: Kp %.3f  Ki %.3f  Kd %.3f\n", kp, ki, kd);
    log_t0 = now_s();
    next_log_ms = 20;
}

void balance_loop_step(unsigned int loop_count)
{
    (void)loop_count;

    /* Read sensors */
    double pitch = get_imu_pitch();     /* degrees */
    double rpm0 = encoder_get_speed(0); /* RPM */
    double rpm1 = encoder_get_speed(1); /* RPM */
    double tilt = pitch - 180.0; /* degrees, 180 = upright, 0 = upside down */

    if(tilt > 180.0)
        tilt -= 360.0;
    else if(tilt < -180.0)
        tilt += 360.0;

    atomic_store(&g_pitch_deg, tilt);
    atomic_store(&g_motor_rpm[0], rpm0);
    atomic_store(&g_motor_rpm[1], rpm1);

    /* Target pitch is upright (0 deg) */
    double theta_target = cmd_pitch_target;
    double error = theta_target - tilt;

    /* TODO: Implement basic P/PI/PID control here.
     *
     * Example:
     *   integral += error * 0.001; // 1 ms
     *   double derivative = (error - prev_error) / 0.001;
     *   double u = kp * error + ki * integral + kd * derivative;
     *
     * Use u to compute motor commands for both motors.
     */

    double kp_now = atomic_load(&g_kp);
    double ki_now = atomic_load(&g_ki);
    double kd_now = atomic_load(&g_kd);

    double t_now = now_s();                                         
    if (!have_tilt) {                                               
        last_tilt = tilt;
        last_tilt_t = t_now;
        have_tilt = 1;
    } else if (tilt != last_tilt || t_now - last_tilt_t > 0.02) {   
        double span = t_now - last_tilt_t;
        double raw_rate = (tilt - last_tilt) / span;                
        tilt_rate += span / (D_TAU + span) * (raw_rate - tilt_rate);
        last_tilt = tilt;
        last_tilt_t = t_now;
    }
    derivative = -tilt_rate;

    double dt = t_now - last_step_t;                                
    last_step_t = t_now;                                            
    if (dt > 0.01)                                                  
        dt = 0.01;
    integral += error * dt;
    if (ki_now > 0.0) {
        integral = fmax(fmin(integral, MAX_DUTY / ki_now), -MAX_DUTY / ki_now); // Anti-windup
    } else {
        integral = 0.0; // Reset integral if Ki is zero
    }

    double u = kp_now*error + ki_now*integral + kd_now*derivative;
    u += SPEED_FF * cmd_measured_speed; // Add speed feedforward term
    double u_steer = cmd_u_steer;
    int fallen = 0;

    if (fabs(error) > 8.0) {
        u = 0.0; // Stop motors if tilt exceeds 0.6 degrees
        integral = 0.0; // Reset integral term to prevent windup
        u_steer = 0.0; // Stop steering if fallen
        fallen = 1;
    }

    double u_left = deadband_comp(u - u_steer);
    double u_right = deadband_comp(u + u_steer);

    float duty0 = -(float)u_left;
    float duty1 = (float)u_right;

    /* Clamp duty to +/- MAX_DUTY */
    if (duty0 > MAX_DUTY)
        duty0 = MAX_DUTY;
    if (duty0 < -MAX_DUTY)
        duty0 = -MAX_DUTY;
    if (duty1 > MAX_DUTY)
        duty1 = MAX_DUTY;
    if (duty1 < -MAX_DUTY)
        duty1 = -MAX_DUTY;

    pwm_set_duty(0, duty0);
    pwm_set_duty(1, duty1);

    last_status.pitch_deg = tilt;
    last_status.pitch_target_deg = theta_target;
    last_status.error_deg = error;
    last_status.pid_output = u;
    last_status.left_pwm = -duty0;
    last_status.right_pwm = duty1;
    last_status.fallen = fallen;
    
    long time_ms = (long)((now_s() - log_t0) * 1000.0);
    if (log_file != NULL && time_ms >= next_log_ms) {
        fprintf(log_file, "%ld,%.2f,%.2f,%s,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f\n",
                time_ms, log_red_percent, log_green_percent, log_color,
                cmd_target_speed, cmd_u_steer, tilt, theta_target, -duty0, duty1,
                cmd_measured_speed, error, u, kp_now, ki_now, kd_now);
        next_log_ms += 20;
        if (next_log_ms % 1000 == 0)
            fflush(log_file);
    }

}

void balance_loop_cleanup(void)
{
    /* Nothing special yet; placeholder for future extensions */
    if (log_file != NULL) {
        fclose(log_file);
        log_file = NULL;
    }
}
