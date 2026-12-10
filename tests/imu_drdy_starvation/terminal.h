#ifndef TERMINAL_H_
#define TERMINAL_H_
static inline void terminal_register_command_callback(
	const char *c, const char *h, const char *a, void (*f)(int, const char **)) {
	(void)c; (void)h; (void)a; (void)f;
}
#endif
