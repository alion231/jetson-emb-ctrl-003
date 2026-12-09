#ifndef VISION_H
#define VISION_H

int vision_init(void);

int vision_read(double *red_percent, double *green_percent);

void vision_cleanup(void);

#endif