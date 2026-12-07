#ifndef SPEECH_H
#define SPEECH_H

#include <stddef.h>

int speech_init(const char *model_path);
int speech_listen(char *text, size_t text_size);
const char *speech_command(const char *word);
void speech_announce(const char *command);
int speech_flush(void);
void speech_cleanup(void);

#endif