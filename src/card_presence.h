#ifndef CARD_PRESENCE_H_
#define CARD_PRESENCE_H_

/* Wires the PA0 button to the PA7 card-present line: PA7 is driven to GND by
 * default and released to floating (high-Z) while the button is held. */
void card_presence_init(void);

#endif
