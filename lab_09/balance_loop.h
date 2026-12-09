#ifndef BALANCE_LOOP_H
#define BALANCE_LOOP_H

#include <stdatomic.h>

typedef struct {
    double pitch_deg;
    double pitch_target_deg;
    double error_deg;
    double pid_output;
    double left_pwm;
    double right_pwm;
    int fallen;
} balance_status_t;

void balance_loop_init(void);
void balance_loop_step(unsigned int loop_count);
void balance_loop_set_gains(double kp, double ki, double kd);
void balance_loop_cleanup(void);

void balance_loop_set_command(double pitch_target_deg, double u_steer, double target_speed, double measured_speed);
void balance_loop_get_status(balance_status_t *status);
void balance_loop_set_vision(double red_percent, double green_percent, const char *detected_color);

/* Shared state for GUI (read-only from GUI thread) */
extern _Atomic double g_pitch_deg;
extern _Atomic double g_motor_rpm[2];
extern _Atomic double g_kp;
extern _Atomic double g_ki;
extern _Atomic double g_kd;

#endif /* BALANCE_LOOP_H */
