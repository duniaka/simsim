#include "apdu.h"

size_t apdu_process(const uint8_t *cmd, size_t n, uint8_t *reply, size_t cap)
{
	(void)cmd; (void)n;
	/* ponytail: stub — replies 6D 00 ("instruction not supported") to any
	 * command. Real T=0 TPDU handling (parse CLA INS P1 P2 P3, Lc/Le,
	 * procedure bytes, per-command replies) goes here; see todo.md. */
	if (cap < 2) return 0;
	reply[0] = 0x6D;
	reply[1] = 0x00;
	return 2;
}
