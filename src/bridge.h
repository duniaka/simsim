#ifndef BRIDGE_H
#define BRIDGE_H

struct iso7816_session; /* the card session this bridge relays (drivers/iso7816-io) */

/*
 * Host <-> device bridge — couples the card session to the browser over WebUSB.
 *
 * This is the composition root, not a codec and not a transport: it is the one
 * place that touches all four lower pieces at once and wires them together —
 *   iso7816_session   the card session: events up, staged replies down
 *   proto_encode      session event  -> device->host wire frame
 *   proto_decode      host->device wire frame -> parsed command
 *   apdu_webusb       the WebUSB pipe: opaque frames, recv/send
 * Nothing below knows the others exist; the bridge is where they meet. See
 * specs/protocol.md (device->host) and specs/protocol-client.md (host->device)
 * for the frame layouts the codecs implement.
 *
 * It runs two pumps in opposite directions, and OWNS the threads they run on —
 * hence the init-only surface below. There is nothing for a caller to tick:
 *
 *   uplink  (card thread, high priority, never sleeps):
 *       loop iso7816_session_step() -> proto_encode() -> apdu_webusb_send().
 *       This is THE card loop the session doc refers to: it must spin so the
 *       iso7816-io oversample ring can't lap unread data, so it cannot block.
 *       It also watches apdu_webusb_connected()'s rising edge to greet (HELLO).
 *
 *   downlink (bridge thread, lower priority, blocks at 0% CPU):
 *       loop apdu_webusb_recv() (sleeps until a host frame) -> proto_decode()
 *       -> validate -> iso7816_session_send / set_atr / set_pps.
 *
 * Splitting them this way is what keeps a browser reply from ever racing a
 * receive on the wire: only the uplink thread calls into the transceiver (via
 * the session); the downlink thread merely stages data behind the session's
 * lock. The session promises this split; the bridge is what realizes it.
 *
 * What the bridge owns that no one below can:
 *   - the proto_encoder frame-ID counter and the scratch frame buffers (the
 *     codecs are pure buffer functions precisely so this state lives here);
 *   - the VALUE-level checks the codecs skip on purpose — proto_decode validates
 *     framing only, so the bridge clamps SET_ATR to 33 and rejects F outside
 *     16..512 before calling the session;
 *   - the connection-level frames that are NOT wire events: HELLO on connect and
 *     the ATR_SET ack for SET_ATR (the session enum has no such events — its
 *     header says these are bridge-level acks) — plus mapping each
 *     iso7816_session_evt to its protocol TYPE.
 *
 * Singleton: this app wires up exactly one card session and one apdu_webusb
 * interface (a static struct apdu_webusb in the .c — see apdu_webusb.h for why
 * that driver is caller-owned but still build-time-bounded), so a per-instance
 * bridge handle would be fiction. State (encoder, buffers, thread objects)
 * lives in the .c. Board/VID/PID and FW_VERSION (the HELLO string) stay there too.
 */

/*
 * Bring up the WebUSB transport, then spawn both pump threads bound to `s`
 * (already iso7816_session_init'd). Returns 0 on success, negative errno if the
 * transport or a thread failed to start. Call once, after the session is up;
 * after it returns the bridge runs on its own — main has nothing left to tick.
 */
int bridge_init(struct iso7816_session *s);

#endif /* BRIDGE_H */
