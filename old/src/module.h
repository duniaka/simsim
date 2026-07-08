#ifndef MODULE_H
#define MODULE_H

/* The one contract main() knows about.
 *
 * A module is a self-contained layer of the emulator. It brings itself up
 * (init) and, if it has ongoing work, advances that work by one non-blocking
 * step (step). A module wires its own dependencies internally — main never
 * passes handles between them, it only orders and ticks them.
 *
 * Each module file defines exactly one descriptor and exports it, e.g.:
 *
 *     const struct module session_module = {
 *         .name = "session",
 *         .init = session_init,
 *         .step = session_step,
 *     };
 */
struct module {
	const char *name;
	int  (*init)(void);  /* bring-up; return 0 on success, <0 on failure */
	void (*step)(void);  /* one cooperative tick; NULL if the module is passive
	                      * (purely interrupt/DMA/callback driven) */
};

#endif /* MODULE_H */
