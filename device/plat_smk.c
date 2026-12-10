/* SPDX-License-Identifier: MPL-2.0
 * Copyright (C) 2026 pourover */
/* fm1-base on the SMK-37 family (the EROK MKE-P37; tools/build.py --board mke): plat.h's buttons, knobs, keys, lights
 * and volume over felucca-bsp boards/smk37 (DUELL's input driver), in place of the FM-1's. Part of plat_fm1.c.
 *
 * The keyboard's own controls reach the app as the stock firmware sends them over USB-MIDI, into the same MIDI-in
 * queue (smk_bridge_poll, from TIMER5 beside usb_poll): an app made for the keyboard as a controller (TOMBA-1 1.3's
 * keyboard map) plays the same on it. The pads: notes 36..51 on channel 10 (top row 40..43 48..51, bottom row 36..39
 * 44..47, left to right, as the stock bank A);
 * the faders: CC 64..67 on channel 1; the mod wheel CC 1, the pitch wheel a bend, channel 1; the knobs: CC 48..55 on
 * channel 6, a count 0..127 each, which follows what the app sends back on those (plat_midi_send: kept here, not sent).
 *
 * KNOB BANK lit: the knobs are the FM-1's instead, K1..K4 its four, K5 SELECT, K6 PRESETS, K7 ALGORITHM, K8 VOLUME.
 * A page button held (FX, ENV, LFO, ARP: their labels' buttons, panel.c) makes K1..K4 the FM-1's four either way.
 * < and > step VOLUME (MASTER: the keyboard has no knob for it). */

uint32_t plat_ms(void) { return fm1_ms; }

static struct {
    volatile uint32_t btn, keys;
    volatile int32_t enc[NE];
    volatile int32_t master;
} remote = {0, 0, {0}, -1};

uint32_t plat_buttons(void)
{
    uint32_t raw = fm1_in.buttons, out = 0, i;
    for (i = 0; i < NB; i++)
        if (raw & (1u << panel.btn[i]))
            out |= 1u << i;
    return out | remote.btn | mirror_in_buttons();
}

uint32_t plat_keys(void) { return (fm1_in.notes | remote.keys | mirror_in_keys()) & ((1u << NKEYS) - 1u); }
static uint32_t plat_remote_keys(void) { return remote.keys; }
uint64_t plat_keys37(void) { return fm1_in.keys | (uint64_t)(remote.keys | mirror_in_keys()) << SMK_KEY_F3; }
uint32_t plat_key_vel(uint32_t k)
{
    uint32_t v = k < FM1_NKEY ? fm1_in.key_vel[k] : 0u;
    return v ? v : 100u;                         /* (a remote's key: no velocity of its own) */
}

static int32_t smk_role[NE];                     /* the knobs' turns for plat_enc's roles (main loop) */
int32_t plat_enc(int role)
{
    int32_t r;
    if (role < 0 || role >= NE)
        return 0;
    r = remote.enc[role] + smk_role[role];
    remote.enc[role] = 0;
    smk_role[role] = 0;
    r += mirror_in_enc(role);
    if (r)
        mirror_enc(role, r);
    return r;
}

static volatile uint32_t master_pos = 3072;      /* MASTER (0..4096): VOLUME, smk_volume_poll */
uint32_t plat_master(void) { return master_pos; }

static int32_t batt_raw;                         /* (main_fm1.c reads it: no thresholds known for this board) */
int plat_battery(void) { return usb.config && !usb.suspended ? 4 : -1; }
#ifdef APP_BATTERY_RAW
int32_t plat_battery_raw(void) { return batt_raw; }
#endif

int plat_headphones(void) { return -1; }         /* (no switch: PB5 is the screen's D/C) */

/* ------------------------------------------------------------------------------------------ the knobs --- */
#define SMK_CCQ 32u                               /* the knobs' CCs, main loop -> TIMER5 */
static volatile uint32_t smk_ccq[SMK_CCQ];
static volatile uint32_t smk_ccq_w, smk_ccq_r;
static uint8_t smk_cc[8];                         /* each knob's count, as the stock firmware keeps it */
static uint8_t smk_bank;                          /* KNOB BANK lit: the FM-1's knobs */
static uint8_t smk_vol = 12;                      /* VOLUME 0..16 (MASTER = 256 a step) */

static void smk_ccq_put(uint32_t pkt)
{
    if (smk_ccq_w - smk_ccq_r >= SMK_CCQ)
        return;
    smk_ccq[smk_ccq_w % SMK_CCQ] = pkt;
    RING_PUBLISH();
    smk_ccq_w++;
}

static void smk_vol_step(int32_t d)
{
    char t[5];
    int32_t v = (int32_t)smk_vol + d, pc;
    v = v < 0 ? 0 : v > 16 ? 16 : v;
    smk_vol = (uint8_t)v;
    master_pos = (uint32_t)v * 256u;
    pc = v * 100 / 16;
    t[0] = pc >= 100 ? '1' : (char)('0' + pc / 10);
    if (pc >= 100) {
        t[1] = '0', t[2] = '0', t[3] = '%', t[4] = 0;
    } else if (pc >= 10) {
        t[1] = (char)('0' + pc % 10), t[2] = '%', t[3] = 0;
    } else {
        t[0] = (char)('0' + pc), t[1] = '%', t[2] = 0;
    }
    app_say("VOLUME", t);
}

/* the main loop, every pass: the buttons that are the platform's, and the knobs (main_fm1.c) */
static void smk_volume_poll(void)
{
    enum { SMK_KNOB_BANK = 0, SMK_LEFT = 2, SMK_RIGHT = 3 };
    static uint32_t was, rep_t;
    static uint8_t started;
    uint32_t b = fm1_in.buttons, pr = b & ~was, held_page, e;
    if (!started) {
        started = 1;
        master_pos = (uint32_t)smk_vol * 256u;
    }
    was = b;
    if (pr & 1u << SMK_KNOB_BANK) {
        smk_bank ^= 1u;
        app_say("KNOBS", smk_bank ? "FM-1 SET" : "KEYBOARD SET");
    }
    if (pr & (1u << SMK_LEFT | 1u << SMK_RIGHT)) {
        smk_vol_step(pr & 1u << SMK_RIGHT ? 1 : -1);
        rep_t = fm1_ms + 400u;                    /* held: again every 120 ms after 0.4 s */
    } else if (b & (1u << SMK_LEFT | 1u << SMK_RIGHT) && (int32_t)(fm1_ms - rep_t) >= 0) {
        smk_vol_step(b & 1u << SMK_RIGHT ? 1 : -1);
        rep_t = fm1_ms + 120u;
    }
    held_page = b & (1u << panel.btn[B_FX] | 1u << panel.btn[B_ENV] | 1u << panel.btn[B_LFO] | 1u << panel.btn[B_ARP]);
    for (e = 0; e < 8u; e++) {
        static const int8_t ROLE[8] = {EN_K1, EN_K2, EN_K3, EN_K4, EN_SELECT, EN_PRESET, EN_ALGO, -1};
        int32_t s = fm1_enc_take(e), v;
        if (!s)
            continue;
        if (smk_bank || (held_page && e < 4u)) {
            if (ROLE[e] >= 0)
                smk_role[ROLE[e]] += s;
            else
                smk_vol_step(s > 0 ? 1 : -1);
            continue;
        }
        v = (int32_t)smk_cc[e] + s;
        v = v < 0 ? 0 : v > 127 ? 127 : v;
        if (v == smk_cc[e])
            continue;
        smk_cc[e] = (uint8_t)v;
        smk_ccq_put(0x0Bu | 0xB5u << 8 | (48u + e) << 16 | (uint32_t)v << 24);
    }
}

/* plat_midi_send's packets: the knobs' counts the app sends back (CC 48..55, channel 6) are the keyboard's, kept here
 * as the stock firmware keeps them, and not sent on -> 1 */
static int smk_midi_out(uint32_t pkt)
{
    uint32_t d1 = pkt >> 16 & 0x7Fu;
    if ((pkt >> 8 & 0xFFu) != 0xB5u || d1 < 48u || d1 > 55u)
        return 0;
    smk_cc[d1 - 48u] = (uint8_t)(pkt >> 24 & 0x7Fu);
    return 1;
}

/* -------------------------------------------------------- the pads, faders, wheels: MIDI in (TIMER5) --- */
static int smk_in(uint32_t pkt)                  /* -> 0: no room (left for the next poll) */
{
    if (mi_w - mi_r >= MQ / 2u)                  /* (half the queue: USB's packets keep their room) */
        return 0;
    return midi_enqueue(pkt, 1u);
}

static void smk_bridge_poll(void)
{
    enum { DEAD = 12, SPAN0 = 80, MOD_LO = 485, MOD_HI = 615 };   /* (DUELL's smk_play.c / smk_wheel.h) */
    static uint8_t ready, fad[4], mod;
    static int32_t pc, plo, phi, mlo, mhi, bend;
    static uint32_t drift_t;
    int32_t v, d, i;
    while (smk_ccq_r != smk_ccq_w) {             /* the knobs */
        if (!smk_in(smk_ccq[smk_ccq_r % SMK_CCQ]))
            return;
        smk_ccq_r++;
    }
    while ((v = smk_pad_take()) >= 0) {          /* the pads: hardware pad 0..7 the top row, 8..15 the bottom, left to
                                                  * right; as the stock bank A sends them: top 40..43 48..51, bottom
                                                  * 36..39 44..47 */
        uint32_t pad = (uint32_t)v >> 8 & 15u, vel = (uint32_t)v & 0x7Fu, q = pad & 7u;
        uint32_t note = (pad >= 8u ? 36u : 40u) + (q < 4u ? q : q + 4u);
        if (vel && !smk_in(0x09u | 0x99u << 8 | note << 16 | vel << 24))
            return;
        if (!vel && !smk_in(0x08u | 0x89u << 8 | note << 16 | 0x40u << 24))
            return;
    }
    if (fm1_in.frames < 300u)                    /* (the readings settle: then where they are is where they start) */
        return;
    if (!ready) {
        ready = 1;
        for (i = 0; i < 4; i++)
            fad[i] = fm1_in.fader[i];
        pc = fm1_in.wheel[0] ? fm1_in.wheel[0] : 1;
        plo = pc - SPAN0, phi = pc + SPAN0, drift_t = fm1_ms;
        v = fm1_in.wheel[1];
        mlo = v < MOD_LO ? v : MOD_LO;
        mhi = v > MOD_HI ? v : MOD_HI;
        mod = 0xFFu;                             /* (unknown: the first move says it) */
    }
    for (i = 0; i < 4; i++) {                    /* the faders: a step of 2, or an end */
        v = fm1_in.fader[i];
        d = v - fad[i];
        if ((d >= 2 || d <= -2 || (d && (v == 0 || v == 127))) && smk_in(0x0Bu | 0xB0u << 8 | (64u + (uint32_t)i) << 16 |
                                                                        (uint32_t)v << 24))
            fad[i] = (uint8_t)v;
    }
    v = fm1_in.wheel[1];                         /* the mod wheel: up = a lower reading */
    if (v < mlo)
        mlo = v;
    if (v > mhi)
        mhi = v;
    v = mhi - v <= DEAD ? 0 : (mhi - v - DEAD) * 127 / (mhi - mlo - DEAD > 1 ? mhi - mlo - DEAD : 1);
    v = v < 0 ? 0 : v > 127 ? 127 : v;
    if (mod == 0xFFu)
        mod = (uint8_t)v;
    d = v - mod;
    if ((d >= 2 || d <= -2 || (d && (v == 0 || v == 127))) && smk_in(0x0Bu | 0xB0u << 8 | 1u << 16 | (uint32_t)v << 24))
        mod = (uint8_t)v;
    v = fm1_in.wheel[0];                         /* the pitch wheel: up = a higher reading; its rest is the centre */
    if (v < plo)
        plo = v;
    if (v > phi)
        phi = v;
    d = v - pc;
    if (d > -DEAD && d < DEAD) {
        if (fm1_ms - drift_t >= 250u) {          /* resting: the centre follows a slow drift */
            pc += d > 0 ? 1 : d < 0 ? -1 : 0;
            drift_t = fm1_ms;
        }
        v = 0;
    } else {
        int32_t up = phi - pc - DEAD, dn = pc - plo - DEAD;
        drift_t = fm1_ms;
        v = d > 0 ? (d - DEAD) * 8191 / (up > 1 ? up : 1) : (d + DEAD) * 8192 / (dn > 1 ? dn : 1);
        v = v < -8192 ? -8192 : v > 8191 ? 8191 : v;
    }
    d = v - bend;
    if ((d >= 64 || d <= -64 || (d && (v == 0 || v == 8191 || v == -8192))) &&
        smk_in(0x0Eu | 0xE0u << 8 | (uint32_t)(v + 8192) % 128u << 16 | (uint32_t)(v + 8192) / 128u << 24))
        bend = v;
}

/* ------------------------------------------------------------------------------------------ the lights --- */
/* The buttons' LEDs, on or off (no dim level on this board): LED i is button i's; PLAY has two, 16 green and 18 red.
 * KNOB BANK's shows its bank. The keys have none; the pads' are not driven */
static void led_pos_init(void) {}
#ifdef APP_DIM_LEVELS
void plat_dim_ns(uint32_t ns) { (void)ns; }
#endif
void plat_lights(uint32_t buttons, uint32_t keys, uint32_t dim_buttons, uint32_t dim_keys, int glow)
{
    enum { SMK_PLAY_GREEN = 16, SMK_PLAY_RED = 18 };
    uint8_t on[SMK_NLED] = {0};
    uint32_t i;
    (void)keys, (void)dim_buttons, (void)dim_keys, (void)glow;
    for (i = 0; i < NB; i++)
        if ((buttons >> i) & 1u)
            on[i == B_PLAY ? SMK_PLAY_RED : panel.btn[i]] = 1;
    if (buttons & LED_PLAY_GREEN)
        on[SMK_PLAY_GREEN] = 1;
    on[0] = smk_bank;
    for (i = 0; i < SMK_NLED; i++)
        fm1_led[i] = on[i];
}
void plat_lights_mid(uint32_t buttons, uint32_t keys) { (void)buttons, (void)keys; }
static uint8_t glow_on = 1, play_red;
void plat_glow(int on) { glow_on = (uint8_t)(on != 0); }
void plat_play_red(int red) { play_red = (uint8_t)(red != 0); }
void plat_leds(uint32_t buttons, uint32_t keys)  /* PLAY green, unless red (recording) */
{
    uint32_t play = 1u << B_PLAY, b = buttons;
    if (!play_red)
        b = (b & ~play) | (buttons & play ? LED_PLAY_GREEN : 0u);
    plat_lights(b, keys, 0, 0, 0);
}
