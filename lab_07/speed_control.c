// Speed control module: PI controller with feedforward and deadband compensation.
// speed_control_init() builds the motor model from deadband.csv and step_response.csv.

#include <stdio.h>
#include <math.h>

#include "speed_control.h"
#include "pwm.h"
#include "encoder.h"

#define ENCODER(m) (1 - (m))
#define DT         0.001
#define TAU_CL     0.05
#define FILTER_TAU 0.005
#define STALE_MS   50
#define MAX_DUTY   0.80
#define MAX_ROWS   20000
#define VEH_WINDOW 20
#define VEH_FILTER_TAU  0.030
#define COUNTS_TO_SPEED (68220200.0 / 4.0 / 1e9)

static double gain = 250.0, tau = 0.1, db_pos = 0.1, db_neg = 0.1;
static double kp, ki, integ, speed_f;
static double duty_buf[MAX_ROWS], speed_buf[MAX_ROWS];
static long last_count;
static int ms_since_edge, active_motor = -1;
static const double enc_fwd_sign[2] = {1.0, 1.0};
static long veh_cnt[VEH_WINDOW][2];
static double veh_t_hist[VEH_WINDOW];
static double veh_t;
static int veh_idx, veh_fill;
static double veh_speed;

static void load_deadband(void)
{
    FILE *fp = fopen("deadband.csv", "r");
    char line[128];
    int t;
    long pos;
    double duty, speed;

    if (fp == NULL)
        return;
    if (fgets(line, sizeof line, fp) != NULL) {
        db_pos = db_neg = 0.0;
        while (fscanf(fp, "%d,%lf,%lf,%ld", &t, &duty, &speed, &pos) == 4) {
            if (duty > db_pos)
                db_pos = duty;
            if (-duty > db_neg)
                db_neg = -duty;
        }
    }
    fclose(fp);
}

static double avg5(int j)
{
    return (speed_buf[j - 4] + speed_buf[j - 3] + speed_buf[j - 2] + speed_buf[j - 1] + speed_buf[j]) / 5.0;
}

static void load_step(void)
{
    FILE *fp = fopen("step_response.csv", "r");
    char line[128];
    int n = 0, t, steps = 0;
    long pos;
    double gain_sum = 0.0, tau_sum = 0.0;

    if (fp == NULL)
        return;
    if (fgets(line, sizeof line, fp) != NULL)
        while (n < MAX_ROWS && fscanf(fp, "%d,%lf,%lf,%ld", &t, &duty_buf[n], &speed_buf[n], &pos) == 4)
            n++;
    fclose(fp);

    for (int i = 1; i < n; i++) {
        if (duty_buf[i - 1] != 0.0 || duty_buf[i] == 0.0)
            continue;
        int end = i;
        while (end < n && duty_buf[end] == duty_buf[i])
            end++;
        if (end - i < 400)
            continue;

        double ss = 0.0;
        for (int j = end - 300; j < end; j++)
            ss += speed_buf[j];
        ss /= 300.0;

        double sign = (duty_buf[i] > 0) ? 1.0 : -1.0;
        double above = fabs(duty_buf[i]) - ((sign > 0) ? db_pos : db_neg);
        if (fabs(ss) < 1e-6 || above < 0.05)
            continue;

        int j = i + 4;
        while (j < end && avg5(j) / ss < 0.632)
            j++;

        gain_sum += ss / (sign * above);
        tau_sum += (j - i) / 1000.0;
        steps++;
    }
    if (steps > 0) {
        gain = gain_sum / steps;
        tau = tau_sum / steps;
    }
}

void speed_control_init(void)
{
    load_deadband();
    load_step();
    kp = tau / (gain * TAU_CL);
    ki = 1.0 / (gain * TAU_CL);
    integ = 0.0;
    speed_f = 0.0;
    active_motor = -1;
    printf("speed_control: deadband +%.2f/-%.2f, gain %.2f per duty, tau %.3f s\n",
           db_pos, db_neg, gain, tau);
}

double speed_control_measure(int motor)
{
    int enc = ENCODER(motor);

    if (motor != active_motor) {
        active_motor = motor;
        last_count = encoder_get_count(enc);
        ms_since_edge = STALE_MS;
    }

    double measured = encoder_get_speed(enc);
    long count = encoder_get_count(enc);

    if (count != last_count) {
        last_count = count;
        ms_since_edge = 0;
    } else if (ms_since_edge < STALE_MS) {
        ms_since_edge++;
    }
    if (ms_since_edge >= STALE_MS)
        measured = 0.0;

    speed_f += DT / (FILTER_TAU + DT) * (measured - speed_f);
    return measured;
}

double speed_control_compute(double target_speed, double limit)
{
    limit = fmax(0.0, fmin(limit, MAX_DUTY));

    double error = target_speed - speed_f;

    double ff = target_speed / gain;
    double fade = fmin(fabs(ff) / 0.02, 1.0);
    if (ff > 0)
        ff += db_pos * fade;
    else if (ff < 0)
        ff -= db_neg * fade;

    double u = ff + kp * error + integ + ki * error * DT;
    if (fabs(u) < limit)
        integ += ki * error * DT;
    return fmax(-limit, fmin(limit, ff + kp * error + integ));
}

void speed_control_reset(void)
{
    integ = 0.0;
}

void speed_control(int motor, double target_speed)
{
    speed_control_measure(motor);
    pwm_set_duty(motor, (float)speed_control_compute(target_speed, MAX_DUTY));
}

void speed_control_cleanup(void)
{
    if (active_motor >= 0)
        pwm_set_duty(active_motor, 0.0f);
    active_motor = -1;
}

void speed_control_vehicle_reset(void)
{
    veh_t = 0.0;
    veh_idx = veh_fill = 0;
    veh_speed = 0.0;
}

double speed_control_vehicle(double dt)
{
    long cnt[2] = { encoder_get_count(0), encoder_get_count(1) };

    veh_t += dt;

    if (veh_fill == VEH_WINDOW) {
        int oldest = veh_idx;
        double span = veh_t - veh_t_hist[oldest];

        if (span > 0.0) {
            double left = enc_fwd_sign[0] * (double)(cnt[0] - veh_cnt[oldest][0]);
            double right = enc_fwd_sign[1] * (double)(cnt[1] - veh_cnt[oldest][1]);
            double raw = 0.5 * (left + right) / span * COUNTS_TO_SPEED;
            veh_speed += dt / (VEH_FILTER_TAU + dt) * (raw - veh_speed);
        }
    }

    veh_cnt[veh_idx][0] = cnt[0];
    veh_cnt[veh_idx][1] = cnt[1];
    veh_t_hist[veh_idx] = veh_t;
    veh_idx = (veh_idx + 1) % VEH_WINDOW;
    if (veh_fill < VEH_WINDOW)
        veh_fill++;

    return veh_speed;
}