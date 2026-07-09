#ifndef ISO7816_SESSION_H
#define ISO7816_SESSION_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/kernel.h>       /* k_msgq + k_mutex for the RX/TX split */
#include <zephyr/drivers/gpio.h> /* gpio_callback for the RST line this session owns */

struct iso7816_io; /* the byte transceiver below (drivers/iso7816-io) */

/*
 * ISO 7816 card-session relay (layer 2).
 *
 * Drives one card session against a reader, but knows nothing about command
 * structure: it waits for a reset, clocks out the stored ATR, then relays raw
 * bytes both ways until the next reset. Every byte off the line goes up as an
 * event; bytes the controller hands down (iso7816_session_send) get clocked out.
 * All meaning — what an APDU is, Lc/Le, procedure bytes, case 1..4 — lives above
 * (the browser is the card brain). The device never parses; it just relays,
 * because we can't assume what the reader will send.
 *
 * This owns the two things that MUST be local for timing: the reader RST line
 * (PA4) — a reset edge is the session trigger — and the ATR (it has to go out
 * within the reset->ATR window, far tighter than a USB round trip). Everything
 * else is a dumb pipe; the ~1 s work-waiting time is plenty for the browser to
 * answer each byte over USB.
 *
 * Direct convention (TS 0x3B) and T=0 char timing only. T=1 and inverse
 * convention are out of scope for this protocol version.
 *
 * No mutable globals: one caller-owned struct iso7816_session per session. Zero
 * it, pass to iso7816_session_init(). All fields are private.
 *
 * Threading — RX and TX are detached: step() runs the receive/relay side on the
 * card thread. send()/set_atr()/set_pps() carry data in from another thread (the
 * WebUSB bridge). They only stage state behind a lock; step() on the card thread
 * is the sole caller of the iso7816-io transceiver, so a browser reply landing
 * can never race a receive on the wire.
 */

/* Session phase — for logging/tests. The FSM owns the transitions. */
enum iso7816_session_state {
    ISO7816_SESSION_WAIT_RST, /* idle, waiting for the reader to pulse RST */
    ISO7816_SESSION_SEND_ATR, /* reset seen — clock the ATR out */
    ISO7816_SESSION_RELAY,    /* powered: relay bytes both ways until next reset */
};

/* What step() drains and returns. Card-thread events are posted by step itself;
 * MODE_UPDATE is posted by set_pps from the bridge thread. Each wire event maps to
 * a device->host protocol TYPE (specs/protocol.md, noted per entry) — the bridge
 * switches on it. HELLO and ATR_SET are bridge-level acks, not wire events, so
 * they aren't here. On EVT_RX_BYTE / EVT_TX_BYTE the byte is in s->byte
 * (EVT_RX_BYTE also sets s->byte_valid = false on a parity failure).
 *
 * Every event carries s->core_time (free-running CPU counter, normalized to
 * 20 MHz ticks = 50 ns/tick) for the protocol envelope, captured when it was
 * posted so a queued event keeps its real time. EVT_RX_BYTE uses the byte's stamp
 * from iso7816-io; the rest read the counter at post. EVT_TX_BYTE is stamped when
 * the send is queued, not when it actually clocks out, so its time is approximate
 * (send is async). There is no card-clock (SPI) timeline — see struct
 * iso7816_io_byte for why. */
enum iso7816_session_evt {
    ISO7816_SESSION_EVT_NONE = 0x00, /* queue empty — keep looping (no wire event) */

    ISO7816_SESSION_EVT_RESET_COLD, /* TYPE 0x02: power applied, reader's first RST assert */
    ISO7816_SESSION_EVT_RESET_SOFT, /* TYPE 0x03: RST re-asserted while powered (warm reset) */
    ISO7816_SESSION_EVT_READY,      /* TYPE 0x04: ATR sent, card now relaying */
    ISO7816_SESSION_EVT_MODE_UPDATE,/* TYPE 0x05: etu changed (set_pps / PPS) */
    ISO7816_SESSION_EVT_IGNORE_1V8, /* TYPE 0x06: reader's 1.8 V class-probe RST, skipped */

    ISO7816_SESSION_EVT_RX_BYTE, /* TYPE 0x07: byte off the line (reader->card), s->byte;
                                  * s->byte_valid=false means parity failed (raw value) */
    ISO7816_SESSION_EVT_TX_BYTE, /* TYPE 0x08: byte clocked out (card->reader), s->byte */

    ISO7816_SESSION_EVT_START_CLOCKING, /* TYPE 0x09: reader started clocking — card powered up */
    ISO7816_SESSION_EVT_STOP_CLOCKING,  /* TYPE 0x0A: reader stopped clocking — card unpowered */

    ISO7816_SESSION_EVT_OVR_HW,   /* TYPE 0x0B: SPI overrun, >=1 sample lost (should never fire) */
    ISO7816_SESSION_EVT_RING_LAP, /* TYPE 0x0C: decoder fell a full DMA ring behind */
};

/* One queued event: type, the byte payload for RX_BYTE/TX_BYTE, and the envelope
 * timestamp captured at post time (so the queue doesn't smear it). */
struct iso7816_session_msg {
    enum iso7816_session_evt type;
    uint8_t  byte;       /* RX_BYTE / TX_BYTE value; ignored otherwise */
    bool     valid;      /* RX_BYTE: parity ok? TX is always true */
    uint16_t etu;        /* MODE_UPDATE: samples per etu now in effect; else unused */
    uint64_t core_time;  /* CPU counter in 20 MHz ticks (50 ns) */
};

/*
 * Caller-owned session handle. Allocate it (static is fine), zero it, pass to
 * iso7816_session_init(). Fields are private — touch them only through the API.
 */
struct iso7816_session {
    struct iso7816_io *io; /* byte transceiver this session runs on */
    enum iso7816_session_state state;

    /* Reader RST line (PA4). The ISR only tallies rising edges (rejecting runts);
     * step() consumes them one at a time so a probe+reset pair is never merged.
     * The callback is embedded so the ISR reaches the session via CONTAINER_OF —
     * no module-global session pointer. */
    struct gpio_callback rst_cb;
    atomic_t rst_edges;       /* rising edges seen so far (ISR-incremented) */
    uint32_t rst_edges_seen;  /* edges step() has consumed */

    struct k_sem *wake;       /* given from the RST ISR so a reset edge wakes the pump */
    bool     clocking;        /* last observed reader-clock state (START/STOP_CLOCKING) */
    bool     probe_seen;      /* consumed the reader's 1.8 V class-probe RST this cold start */
    bool     rx_arm_pending;  /* ATR queued; arm RX only once it has finished clocking out, so
                               * the grid locks past the TX->RX turnaround, not on its glitch */
    int64_t  probe_deadline;  /* uptime by which a lone probe edge is abandoned (ms) */

    uint8_t atr[33]; /* bytes to reply with on the next reset (ISO 7816-3 caps the ATR at 33) */
    size_t  atr_len;

    /* Payload of the event step() just returned (valid until the next step()).
     * byte/byte_valid apply to RX_BYTE/TX_BYTE; etu applies to MODE_UPDATE;
     * core_time applies to every event and goes straight into the protocol
     * envelope. */
    uint8_t  byte;
    bool     byte_valid;
    uint16_t etu;
    uint64_t core_time;

    /* Event queue — step() posts card-thread events, set_pps posts MODE_UPDATE,
     * step() drains one per call. k_msgq is the multi-producer lock. 512-deep
     * covers a full reply burst with headroom; if the bridge stalls and it fills,
     * step() drops the event (see its doc) — catching up is the client's problem. */
    struct k_msgq evt_q;
    char evt_q_buf[512 * sizeof(struct iso7816_session_msg)]; /* 512-deep */

    /* Outgoing bytes staged by send() (bridge thread), clocked out by step()
     * (card thread) so the transceiver stays single-threaded. Sized to the max
     * SEND_BYTES payload (APDU_WEBUSB_MAX_FRAME 512 − 7-byte host envelope). */
    uint8_t tx_pend[505];
    size_t  tx_pend_len;  /* 0 = nothing staged */
    /* Card-thread scratch: tx_pend is copied here under tx_lock (one small memcpy)
     * so the actual, longer send runs unlocked — keeps the bridge's send() from
     * blocking on the card thread's transmit. Card-thread-only, never shared. */
    uint8_t tx_flush[505];
    /* Guards tx_pend and atr against a torn read. The bridge thread memcpy's a
     * reply in while the card thread (higher priority) may read it out; a plain
     * shared write is unsafe because an interrupt (kernel tick, DMA-done, RST
     * ISR) can reschedule the card thread mid-memcpy and hand it a half-written
     * buffer. A mutex is correct regardless of thread priorities/ISRs; priority
     * inheritance bounds the card thread's block to one small memcpy, and that
     * only when a reply is actually staged. One reply is in flight at a time
     * (send() rejects otherwise), so a single locked buffer suffices — no queue. */
    struct k_mutex tx_lock;
};

/*
 * Bind the session to an already-init'd iso7816-io, latch the power-on ATR, set up
 * the RST line, and park in WAIT_RST. Also inits the event queue and tx mutex
 * (so zeroing the struct is not enough — call this). Call once.
 */
void iso7816_session_init(struct iso7816_session *s, struct iso7816_io *io);

/*
 * Arm the whole relay with one wake semaphore: a reset edge (RST GPIO ISR) and
 * fresh RX samples both nudge the caller's pump, so it can sleep on the sem instead
 * of busy-polling. Forwards to iso7816_io_set_wake, so this one call wires both the
 * session and its iso7816_io. Give-only, caller-owned, optional. Call once after
 * init.
 */
void iso7816_session_set_wake(struct iso7816_session *s, struct k_sem *wake);

/*
 * Advance the session one tick, then return the next event off the queue (or
 * EVT_NONE if empty). Services a reset, clocks the ATR, decodes one inbound byte
 * (posting EVT_RX_BYTE), and drains any bytes staged by send() (posting one
 * EVT_TX_BYTE each) — posting wire events as they happen. One event per call, so
 * keep calling until EVT_NONE. On return the payload is in s->byte/s->byte_valid
 * (byte events) and the envelope timestamp in s->core_time (every event). If the
 * event queue is full (bridge not draining), the event is dropped rather than
 * blocking the card loop; the drop is not signalled, so the client must notice it
 * (a lost byte shows up as a malformed frame in its own reassembly).
 * Non-blocking; call it in a loop on the card thread.
 */
enum iso7816_session_evt iso7816_session_step(struct iso7816_session *s);

/*
 * Swap in a new ATR for the *next* reset (e.g. SET_ATR arrived over WebUSB).
 * Copied in under tx_lock (truncated to 33 bytes). Does not resend on its own.
 * Safe from the bridge thread.
 */
void iso7816_session_set_atr(struct iso7816_session *s, const uint8_t *atr, size_t atr_len);

/*
 * Stage bytes to clock onto the I/O line (the browser's reply to whatever it saw
 * come up). Copied in under tx_lock; step() sends them on its next tick and posts
 * a TX_BYTE per byte. Returns false (nothing staged) if:
 *   - the session isn't in RELAY (no live exchange to answer), or
 *   - a previous send is still staged or clocking out — one reply at a time; the
 *     caller must wait for it to finish (its TX_BYTEs) before sending again. We
 *     reject rather than overwrite so a second write can't corrupt an in-flight one.
 *   - `len` exceeds tx_pend (505).
 * Non-blocking, safe from the bridge thread.
 */
bool iso7816_session_send(struct iso7816_session *s, const uint8_t *bytes, size_t len);

/*
 * Apply a PPS-negotiated bit rate. The browser runs the PPS exchange as ordinary
 * relayed bytes, then calls this with the agreed etu. Forwards to
 * iso7816_io_set_etu_size (lands at the next byte boundary) and posts
 * ISO7816_SESSION_EVT_MODE_UPDATE so the controller can confirm the new rate to
 * the browser. Only the etu changes — the reader owns the clock, we don't touch
 * it. `etu_clocks` is reader-clocks-per-bit (default 372, range 16..512). Safe
 * from the bridge thread.
 */
void iso7816_session_set_pps(struct iso7816_session *s, uint16_t etu_clocks);

#endif /* ISO7816_SESSION_H */
