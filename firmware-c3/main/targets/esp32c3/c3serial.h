// SPDX-License-Identifier: GPL-3.0-or-later
// The receiver (c3run.h) between two slots: channels to a flight controller, commands, watchdog. Nothing here waits.
// Starts at power-on if a binding is stored. RUN [seconds] | STOP. While it runs these are answered at once: RUN? | TXSERCH? (channels) | TXSER?, and for tests
// RUNGAP ms [1] (hear nothing for so long; 1: as if the transmitter had also been restarted) and RUNHANG (tests the watchdog; RUNAUTO tests the start). Any other line stops it and is
// then carried out; a bound board goes on by itself when no command has come for 10 s, except after STOP.
// Serial output, off until TXSER sets it (stored): TXSER 0 CRSF 420000 baud | 2 SBUS | -1 off, numbers as on the S3. TXSERLOOP 1: test, the UART hears itself (SBUS then not inverted: the chip's loop cannot do that).
#pragma once
#include "driver/uart.h"
#include "hal/uart_ll.h"
#include "esp_private/esp_clk.h"
#include "c3run.h"
enum { SER_PIN = 4, SER_CRSF = 0, SER_SBUS = 2, SER_OFF = 255, RUN_WDT = 500 };        // GPIO4 is free on the usual boards; ms
#define SER_HW UART_LL_GET_HW(1)
static struct { uint8_t proto; bool loop, open; unsigned frames, full; uint32_t rc_ms, link_ms, sent, got, sent_sum, got_sum, crc_ok; uint8_t in[64]; int in_n; } S = {.proto = SER_OFF};
static char run_line[128], run_text[600]; static unsigned run_text_n, run_text_at;     // a command that stopped us; answers on their way out
static bool run_auto, run_held; static uint32_t run_quiet, run_until, run_poll_n; static wdt_hal_context_t run_wdt; static UBaseType_t run_prio;
static void ser_configure(void) {
    if (S.open) { gpio_reset_pin(SER_PIN); S.open = false; }
    if (S.proto != SER_CRSF && S.proto != SER_SBUS) return;
    const bool sbus = S.proto == SER_SBUS; const uart_config_t c = {.baud_rate = sbus ? 100000 : 420000, .data_bits = UART_DATA_8_BITS, .parity = sbus ? UART_PARITY_EVEN : UART_PARITY_DISABLE,
        .stop_bits = sbus ? UART_STOP_BITS_2 : UART_STOP_BITS_1, .source_clk = UART_SCLK_DEFAULT};
    if (uart_param_config(UART_NUM_1, &c) != ESP_OK) return;       // no driver: the hardware's own 128 bytes are enough
    uart_set_line_inverse(UART_NUM_1, sbus && !S.loop ? UART_SIGNAL_TXD_INV : 0); uart_set_loop_back(UART_NUM_1, S.loop);
    if (uart_set_pin(UART_NUM_1, SER_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) return;
    uart_ll_txfifo_rst(SER_HW); uart_ll_rxfifo_rst(SER_HW); S.sent = S.got = S.sent_sum = S.got_sum = S.crc_ok = 0; S.in_n = 0; S.open = true;
}
static void ser_put(const uint8_t *f, int n) {
    if (uart_ll_get_txfifo_len(SER_HW) < (uint32_t)n) { S.full++; return; }
    uart_ll_write_txfifo(SER_HW, f, (uint32_t)n); S.frames++; S.sent += (uint32_t)n; if (S.loop) for (int i = 0; i < n; i++) S.sent_sum = S.sent_sum * 31 + f[i];
}
static void ser_hear(void) {                                       // loop test: what came back
    uint8_t b[64]; uint32_t n;
    while ((n = uart_ll_get_rxfifo_len(SER_HW)) > 0) {
        if (n > sizeof b) n = sizeof b;
        uart_ll_read_rxfifo(SER_HW, b, n); S.got += n;
        for (uint32_t i = 0; i < n; i++) {
            S.got_sum = S.got_sum * 31 + b[i]; S.in[S.in_n++] = b[i]; if (S.in[0] != 0xC8) S.in_n = 0;
            if (S.in_n > 1 && S.in_n == S.in[1] + 2) { S.crc_ok += crsf_crc8(S.in + 2, S.in_n - 3) == S.in[S.in_n - 1]; S.in_n = 0; } else if (S.in_n == (int)sizeof S.in) S.in_n = 0;
        }
    }
}
// CRSF: channels with every packet that counts, none when packets stop, that is its failsafe; link quality 10 times a second, 0 % without a link.
// SBUS: every 8 ms until the failsafe, then nothing. Before the first packet that counts nothing at all.
static void ser_run(uint32_t now) {
    if (!S.open || !R.sticks) return;
    uint8_t f[32];
    if (S.proto == SER_SBUS) { if (R.ok && now - S.rc_ms >= 7) { S.rc_ms = now; ser_put(f, frame_sbus(R.chan, !R.fresh, f)); R.fresh = false; } }
    else {
        if (R.fresh) { R.fresh = false; ser_put(f, frame_channels(R.chan, &R.link, f)); }
        else if (now - S.link_ms >= 100) { S.link_ms = now; link_info_t l = R.link; if (!R.ok) l.lq = 0; ser_put(f, frame_link(&l, f)); }
    }
    if (S.loop) ser_hear();
}
// Answers while the link runs: they leave in small pieces, one per slot. What does not fit is dropped.
static void run_say(const char *fmt, ...) {
    if (run_text_at == run_text_n) run_text_at = run_text_n = 0;
    const int room = (int)(sizeof run_text - run_text_n); va_list ap; va_start(ap, fmt); const int n = vsnprintf(run_text + run_text_n, (size_t)room, fmt, ap); va_end(ap);
    if (n > 0 && n < room) run_text_n += (unsigned)n;
}
static void run_status(void) {
    run_say("RUN state=%d hz=%d lq=%d rssi=%d snr=%d failsafe=%d | %u/s packets=%u control=%u | ms: first lock=%u control=%u relock=%u | locks=%u back=%u lost=%u failsafes=%u rate=%u",
        R.state, R.state ? rp->hz : 0, R.ok ? R.link.lq : 0, R.link.rssi, R.link.snr, !R.ok, R.sec_i, R.packets, R.sticks, R.first_ms, R.ctrl_ms, R.relock, R.locks, R.back, R.losses, R.failsafes, R.changes);
    run_say(" | gate opened=%u jumps=%u far=%u repaired=%u/%u | catch=%u place=%u ghosts=%u hits=%u late=%lu busy=%lu us up=%lu ms reset=%d stack=%u\n", R.gate.opened, R.gate.jumps, R.gate.far, R.fixed, R.tried, R.catches, R.places, R.ghosts, R.hits, R.late, R.busy_max, run_ms() - R.up_ms, (int)esp_reset_reason(), (unsigned)uxTaskGetStackHighWaterMark(NULL));
    R.busy_max = 0;
}
static bool run_query(const char *l) {
    int v, w = 0;
    if (!strcmp(l, "RUN?")) { run_status(); return true; }
    if (!strcmp(l, "TXSERCH?")) { run_say("TXS channels us"); for (int k = 0; k < CHANNELS; k++) run_say(" %d", R.sticks ? crsf_us(R.chan[k]) : 0); run_say(" failsafe=%d hybrid=%d power=%d\n", !R.ok, R.hybrid, R.power); return true; }
    if (!strcmp(l, "TXSER?")) { run_say("TXS serial proto=%d open=%d loop=%d frames=%u full=%u | loop: sent=%lu back=%lu same=%d crsf ok=%lu\n", S.proto == SER_OFF ? -1 : S.proto, S.open, S.loop, S.frames, S.full, S.sent, S.got, S.sent == S.got && S.sent_sum == S.got_sum, S.crc_ok); return true; }
    if (sscanf(l, "RUNGAP %d %d", &v, &w) >= 1 && v > 0 && v <= 60000) { R.deaf = true; R.deaf_ms = run_ms() + (uint32_t)v; if (w) { R.at.t += 123456; R.at.n += 77; } run_say("OK gap\n"); return true; }
    return false;
}
static bool run_pump(void) {
    const uint32_t now = run_ms();
    portENABLE_INTERRUPTS(); __asm__ volatile("nop; nop; nop; nop"); portDISABLE_INTERRUPTS();        // the clock tick and the second command port; no other task runs (priority)
    wdt_hal_write_protect_disable(&run_wdt); wdt_hal_feed(&run_wdt); wdt_hal_write_protect_enable(&run_wdt);
    run_clock(now); ser_run(now);
    if (run_text_at < run_text_n) { const unsigned n = run_text_n - run_text_at; run_text_at += burst_serial_try_send(run_text + run_text_at, n > 63 ? 63 : n); }
    if (++run_poll_n % 8 == 0) {
        const int got = burst_serial_poll_line(run_line, sizeof run_line);
        if (got > 0 && !strcmp(run_line, "RUNHANG")) for (;;) {}
        if (got > 0 && run_query(run_line)) run_line[0] = 0; else if (got) { if (got < 0) run_line[0] = 0; R.stop = true; }
    }
    if (run_until && (int32_t)(now - run_until) >= 0) R.stop = true;
    return !R.stop;
}
// The gain tables age with the chip's temperature: without a link they are measured again now and then, and waiting tasks of the system get a moment.
static void run_radio(void) {
    if (gain_mode != GAIN_MANUAL) c3_agc = true;                  // set by itself (c3work.h), unless GAIN MANUAL was used
    if (c3_agc) { gain_mode = GAIN_MANUAL; c3_gain = 0; gain_code = c3_gains[0]; }
    frequency_mhz = 2440; rx_ready = false; prepare_rx(); esp_wifi_set_promiscuous(false); vTaskDelay(5);
}
static void run_enter(void) { run_prio = uxTaskPriorityGet(NULL); vTaskPrioritySet(NULL, configMAX_PRIORITIES - 1); portDISABLE_INTERRUPTS(); }
static void run_leave(void) { portENABLE_INTERRUPTS(); vTaskPrioritySet(NULL, run_prio); }
static void run_watch(bool on) {
    if (on) { wdt_hal_init(&run_wdt, WDT_RWDT, 0, false); wdt_hal_write_protect_disable(&run_wdt);
        wdt_hal_config_stage(&run_wdt, WDT_STAGE0, (uint32_t)((uint64_t)esp_clk_slowclk_cal_get() ? (uint64_t)RUN_WDT * 1000 * (1 << 19) / esp_clk_slowclk_cal_get() : 75000), WDT_STAGE_ACTION_RESET_SYSTEM);
        wdt_hal_enable(&run_wdt); wdt_hal_write_protect_enable(&run_wdt);
    } else wdt_hal_deinit(&run_wdt);
}
static void run_link(int seconds) {
    if (c3_seed < 0) { uint8_t u[6]; if (!elrs_uid_load(u)) { reply("ERR not bound\n"); return; } c3_uid(u); }
    if (!FM && !(FM = heap_caps_malloc(sizeof *FM, MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL))) { reply("ERR memory\n"); return; }
    const bool ser = !S.open || S.loop; memset(&R, 0, sizeof R); memset(&F, 0, sizeof F); memset(find_floor, 0, sizeof find_floor); H.denom = 0; run_text_n = run_text_at = 0; run_line[0] = 0;
    for (int k = 0; k < CHANNELS; k++) R.chan[k] = k == 4 || k == 13 ? 191 : 992;       // switches that have not arrived yet: middle
    if (ser) ser_configure();
    run_radio(); R.at.rate = 250; R.up_ms = R.since = R.last_ms = run_ms(); run_until = seconds ? R.up_ms + (uint32_t)seconds * 1000 : 0;
    uint32_t radio = R.up_ms; run_watch(true); run_enter();
    while (!R.stop) {
        run_turn();
        if (R.state == 0 && run_ms() - radio > 20000) { run_leave(); run_radio(); run_enter(); radio = run_ms(); } else if (R.state) radio = run_ms();
    }
    run_leave(); run_watch(false); R.state = 0; R.ok = false; if (c3_agc) { gain_mode = GAIN_HARDWARE; c3_agc = false; } esp_wifi_set_promiscuous(true); rx_ready = false;
    if (S.open && S.loop) { vTaskDelay(20); ser_hear(); }
    if (run_text_at < run_text_n) (void)send_bytes(run_text + run_text_at, run_text_n - run_text_at);
    run_text_n = run_text_at = 0; run_status(); (void)send_bytes(run_text, run_text_n); run_text_n = 0;
}
static bool run_command(const char *l) {
    int v = 0; if (!strcmp(l, "STOP")) { run_held = true; reply("OK stopped\n"); return true; }
    if (!strcmp(l, "RUN") || (sscanf(l, "RUN %d", &v) == 1 && v > 0)) { run_held = false; reply("OK running, any line stops\n"); run_link(v); return true; }
    if (!strcmp(l, "RUNAUTO")) { run_auto = true; run_held = false; reply("OK starts by itself after 10 s\n"); return true; }       // test: as if a binding were stored
    if (sscanf(l, "TXSERLOOP %d", &v) == 1) { S.loop = v != 0; ser_configure(); reply("OK loop\n"); return true; }
    if (sscanf(l, "TXSER %d", &v) == 1) {
        if (v != -1 && v != SER_CRSF && v != SER_SBUS) { reply("ERR TXSER 0 CRSF | 2 SBUS | -1 off\n"); return true; }
        nvs_handle_t h; bool ok = nvs_open("elrs", NVS_READWRITE, &h) == ESP_OK; if (ok) { ok = nvs_set_u8(h, "ser", (uint8_t)v) == ESP_OK && nvs_commit(h) == ESP_OK; nvs_close(h); }
        S.proto = (uint8_t)v; ser_configure(); reply(ok ? "OK saved\n" : "ERR nvs\n"); return true;
    }
    if (run_query(l)) { (void)send_bytes(run_text, run_text_n); run_text_n = run_text_at = 0; return true; }
    return false;
}
static void handle_command(char *line);
static void run_handle(char *line) {                               // from the prompt, then the line that stopped the receiver
    for (;;) {
        run_line[0] = 0; handle_command(line); if (!strncmp(line, "BIND ", 5)) { uint8_t u[6]; c3_seed = -1; run_auto = elrs_uid_load(u); }
        if (!run_line[0]) break;
        strcpy(line, run_line);
    }
    run_quiet = run_ms();
}
static void run_idle(void) {
    if (!run_auto || run_held || run_ms() - run_quiet < 10000) return;
    run_link(0); char line[sizeof run_line]; strcpy(line, run_line); if (line[0]) run_handle(line); run_quiet = run_ms();
}
static void run_start(void) {                                      // at power-on
    uint8_t u[6]; nvs_handle_t h; if (nvs_open("elrs", NVS_READONLY, &h) == ESP_OK) { nvs_get_u8(h, "ser", &S.proto); nvs_close(h); }
    ser_configure(); run_auto = elrs_uid_load(u); run_quiet = run_ms() - 10000;
}
