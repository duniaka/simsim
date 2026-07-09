#ifndef ISO7816_IO_H
#define ISO7816_IO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct k_sem; /* caller-owned wake object; see iso7816_io_set_wake */

/*
 * ISO 7816 I/O line driver (layer 2).
 *
 * Uses the STM32 SPI1 peripheral as a reader-clocked slave to bitbang one
 * half-duplex ISO 7816 I/O line, and does the character framing itself:
 *   - receive: oversample the line, decode start/data/parity -> one byte.
 *   - send:    encode bytes -> waveform, drive the line, return to receiving.
 *
 * So the layer above sees a plain byte transceiver (receive_byte/send_bytes),
 * never samples, and never anything about what the bytes MEAN. This driver knows
 * only the character frame (start + 8 data + parity + stop/guard), which is shared by
 * T=0 and T=1; command/APDU structure is not its job and lives above. The reader
 * owns the clock and reset; this driver is reactive — when the reader stops
 * clocking, receiving just freezes and resumes on its own.
 *
 * Direct convention only: TS = 0x3B, data LSB-first, high = 1, even parity.
 * (Inverse convention 0x3F is not supported.)
 *
 * No mutable global state: every call takes a caller-owned `struct iso7816_io`.
 * Board binding (which SPI, DMA stream, pins) stays a build-time constant in the
 * .c — the STM32 LL API wants typed peripheral pointers, not runtime handles.
 */

/* Receive ring size, in bytes of oversamples. Power of two. Enlarge only if
 * iso7816_io_receive_byte ever falls behind and the ring laps unread data. */
#ifndef ISO7816_IO_RX_BUF_LEN
#define ISO7816_IO_RX_BUF_LEN 4096
#endif

/* TX waveform scratch, in bytes. send_bytes() encodes the whole message into
 * this before handing it to DMA, so it bounds what one call can queue: bytes
 * = ceil((tx_guard_etu + 13*len) * etu_clocks / 8). 65536 covers a full
 * 505-byte reply (the APDU_WEBUSB frame cap) out past etu_clocks ~= 100; a
 * slower negotiated etu with a large reply may not fit — send_bytes then
 * declines to queue it, the same as a dead clock. */
#ifndef ISO7816_IO_TX_BUF_LEN
#define ISO7816_IO_TX_BUF_LEN 65536
#endif

/*
 * One received byte plus when it was framed. core_time is a free-running CPU
 * counter (e.g. DWT CYCCNT) normalized to 20 MHz ticks (50 ns/tick), captured when
 * the byte finished framing — the layer above carries it straight up into the
 * protocol envelope (specs/protocol.md). We do NOT stamp a card-clock (SPI) time:
 * the absolute sample count isn't reliable in this config, and the CPU clock —
 * which never freezes when the reader stops clocking — is enough to time the stream.
 */
struct iso7816_io_byte {
    uint8_t val;
    uint64_t core_time;
};

/* Immutable setup, passed once to iso7816_io_init(). */
struct iso7816_io_config {
    uint16_t etu_clocks; /* reader clocks per bit (ISO 7816 default 372) */
    uint8_t tx_guard_etu; /* idle guard time (etus) before the driver starts driving */
};

/*
 * Caller-owned handle. Allocate it (static is fine), zero it, pass to
 * iso7816_io_init(). All fields are private — read/write only through the API.
 */
struct iso7816_io {
    struct iso7816_io_config cfg;
    uint8_t rx_buf[ISO7816_IO_RX_BUF_LEN]; /* DMA oversample ring */
    uint32_t rx_wraps; /* ring laps seen so far */
    uint32_t rx_ndtr_prev; /* last DMA countdown, to spot a lap */
    /* progress of the byte currently being assembled (local decode cursor only,
     * not a timestamp — see struct iso7816_io_byte) */
    uint64_t rx_pos; /* sample cursor within the ring */
    uint64_t rx_start; /* etu-grid anchor: start-bit sample of the current/next byte */
    int8_t rx_bit; /* next data bit 0..8; -1 = unlocked (find first edge), -2 = hunting next start on grid */
    uint8_t rx_acc;
    struct k_sem *wake; /* given on fresh oversamples (RX DMA HT/TC); NULL = none */
    bool tx_active; /* mid-send: half-duplex, ignore RX  */
    uint8_t tx_buf[ISO7816_IO_TX_BUF_LEN]; /* send_bytes()'s encoded waveform */
};

/* Configure SPI1 slave + DMA and latch cfg into `su`. Call once. */
void iso7816_io_init(struct iso7816_io *su, const struct iso7816_io_config *cfg);

/*
 * Change the bit period after init. The reader renegotiates Fi/Di over PPS, so
 * the etu isn't fixed at the power-on 372 — feed the new value here and every
 * following receive/send uses it. Takes effect at the next byte boundary, not
 * mid-byte; call it between characters (e.g. right after the PPS exchange).
 */
void iso7816_io_set_etu_size(struct iso7816_io *su, uint16_t etu_clocks);

/*
 * Register a wake semaphore the driver gives from the RX DMA half/full-transfer
 * IRQ whenever fresh oversamples land, so the caller can sleep on the receive
 * path instead of busy-polling: wait on the sem, drain iso7816_io_receive_byte
 * until RX_NONE, wait again. It's a hint about *when* to poll, not a byte-ready
 * flag — a wake can arrive mid-character, so receive_byte may still return
 * RX_NONE right after one; just wait again. Pass a binary sem (max count 1) so a
 * burst of samples coalesces into a single pending wake.
 *
 * The driver only gives it, never takes; the k_sem_take stays with the caller.
 * When the reader stops clocking no samples land and no wake comes, so the caller
 * MUST wait with a timeout to still notice a dead clock (card removed). Optional:
 * leave NULL for the old free-running poll behaviour. Call once after init.
 */
void iso7816_io_set_wake(struct iso7816_io *su, struct k_sem *wake);

/*
 * Begin (or restart) receiving: re-arms sampling and drops any half-read byte.
 * Call at the start of a session and after a reset.
 */
void iso7816_io_start_rx(struct iso7816_io *su);

enum iso7816_io_rx {
    ISO7816_IO_RX_NONE = 0, /* not enough samples yet — try again later */
    ISO7816_IO_RX_BYTE, /* out->val holds a good byte */
    ISO7816_IO_RX_PARITY, /* a byte framed but parity failed (out->val = raw value) */
};

/*
 * Try to decode one byte off the line. Non-blocking. One byte at a time: the
 * caller reads a byte, does whatever it wants with it, then asks again. Call it
 * often enough that the ring can't lap unread data. On RX_BYTE / RX_PARITY, *out
 * holds the value and its core_time stamp (struct iso7816_io_byte); on RX_NONE it
 * is untouched.
 *
 * Returns ISO7816_IO_RX_NONE while a send is in flight (tx_active): the line is
 * ours, so anything on it is our own echo — never decode it as an inbound byte.
 * Sampling resumes cleanly once send_bytes returns the line to receiving.
 */
enum iso7816_io_rx iso7816_io_receive_byte(struct iso7816_io *su, struct iso7816_io_byte *out);

/*
 * Is the reader actually clocking? Waits up to about one clock period for a
 * clock edge and returns true if one comes, false if it's dead. Cheap probe —
 * use it to notice the reader started or stopped clocking between bytes.
 */
bool iso7816_io_clock_alive(struct iso7816_io *su);

/*
 * Queue the whole buffer to go out as characters. Encodes the bytes into the TX
 * waveform buffer and hands it to DMA, then returns — it does NOT wait for the
 * frame to finish clocking out (the reader supplies the clock, so that could take
 * a while). Sets tx_active now; the DMA-complete IRQ clears it and returns the
 * line to receiving, so receive_byte ignores the echo for the whole send without
 * this call blocking. Returns false if the clock is dead (no edge within ~one
 * clock period) so nothing was queued. Only one send may be in flight; calling
 * while tx_active is a no-op.
 */
bool iso7816_io_send_bytes(struct iso7816_io *su, const uint8_t *src, size_t len);

/*
 * Busy-wait `etu` etus by counting reader clock edges — for protocol timing
 * that isn't a byte (e.g. pauses around the ATR). Bounded: returns false if the
 * reader clock stalls (no edge within SCK_WAIT_TIMEOUT_US) rather than spinning
 * forever, true once the full span elapsed.
 */
bool iso7816_io_wait_etu(struct iso7816_io *su, int etu);

#endif /* ISO7816_IO_H */
