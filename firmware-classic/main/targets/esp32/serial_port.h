// SPDX-License-Identifier: GPL-3.0-or-later
// Control channels to the outside: UART1 on GPIO19 (output only; GPIO18 is kept free for an input) as CRSF or SBUS, and the servo outputs of outputs.h.
// Off until TXSER or TXOUT turns something on (stored). One task on core 1, below the decoder, sends the frames.
#pragma once
#include "driver/uart.h"
#include "esp_rom_gpio.h"
#include "soc/gpio_sig_map.h"
#include "serial_frames.h"
#include "outputs.h"
enum { SER_CRSF, SER_CRSF_INV, SER_SBUS, SER_SBUS_INV, SER_OFF = 255 };       // numbers as in ELRS
#define SER_PORT UART_NUM_1
enum { SER_TX = 19 };
static volatile uint8_t ser_proto = SER_OFF; static volatile bool ser_again; static bool ser_open; static TaskHandle_t ser_task;
static volatile unsigned ser_packets; static unsigned ser_sent, ser_echo, ser_bad; static volatile int ser_loop;      // ser_loop: test, read our own output pin and compare
static link_info_t ser_link; static bool chan_hybrid; static volatile int64_t ser_deaf;
static bool model_ok(uint8_t asked) { return ((asked ^ elrs_model) & 63) == 0; }       // as ELRS: no channels to a vehicle that is not the selected model
// From the decoder: every packet that belongs to the locked link, after combo_record() has checked it.
static void ser_packet(const uint8_t *p, int32_t slot, int64_t t, int rssi, int snr_q4) {
    const history_t *h = &combo.rx;
    if (!h->matched) return;
    if ((p[0] & 3) == 2 && h->sync_slot == slot) chan_hybrid = p[4] & 1;          // how the switches are packed; only a complete SYNC packet of our transmitter
    if ((p[0] & 3) || h->rc_slot != slot || !model_ok(h->model) || t < ser_deaf || !out_values(p, slot, chan_hybrid, t)) return;
    const int expected = h->denom ? 64 - 64 / h->denom : 64, lq = (100 * __builtin_popcountll(h->valid) + expected / 2) / expected;
    portENTER_CRITICAL(&out_mux); ser_link = (link_info_t){rssi > -1 ? -1 : rssi, lq > 100 ? 100 : lq, snr_q4 / 4, rp->code, chan_power}; portEXIT_CRITICAL(&out_mux);
    ser_packets++; if (ser_task) xTaskNotifyGive(ser_task);
}
static void ser_configure(uint8_t p) {
    if (ser_open) { uart_driver_delete(SER_PORT); gpio_reset_pin((gpio_num_t)SER_TX); gpio_set_pull_mode((gpio_num_t)SER_TX, GPIO_FLOATING); ser_open = false; }
    if (p == SER_OFF) return;
    const bool sbus = p >= SER_SBUS, inv = p == SER_CRSF_INV || p == SER_SBUS;       // SBUS is inverted by nature
    const uart_config_t c = {.baud_rate = sbus ? 100000 : 420000, .data_bits = UART_DATA_8_BITS, .parity = sbus ? UART_PARITY_EVEN : UART_PARITY_DISABLE,
        .stop_bits = sbus ? UART_STOP_BITS_2 : UART_STOP_BITS_1, .source_clk = UART_SCLK_DEFAULT};
    if (uart_driver_install(SER_PORT, 256, 256, 0, NULL, 0) != ESP_OK) return;
    if (uart_param_config(SER_PORT, &c) != ESP_OK || uart_set_line_inverse(SER_PORT, inv ? UART_SIGNAL_TXD_INV | UART_SIGNAL_RXD_INV : 0) != ESP_OK ||
        uart_set_pin(SER_PORT, SER_TX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) { uart_driver_delete(SER_PORT); return; }
    if (ser_loop) { gpio_input_enable((gpio_num_t)SER_TX); esp_rom_gpio_connect_in_signal(SER_TX, U1RXD_IN_IDX, false); }
    ser_open = true;
}
static void ser_send(const uint8_t *f, int n) {
    if (ser_loop) uart_flush_input(SER_PORT);
    uart_write_bytes(SER_PORT, f, (size_t)n); ser_sent++;
    if (ser_loop) { uint8_t b[64]; const bool ok = uart_read_bytes(SER_PORT, b, (uint32_t)n, pdMS_TO_TICKS(8)) == n && !memcmp(b, f, (size_t)n); if (ok) ser_echo++; else ser_bad++; }
}
static void ser_run(void *arg) {
    (void)arg; unsigned seen = 0; int64_t t_rc = 0, t_link = 0; uint8_t proto = SER_OFF;         // proto: what the port is set up for
    for (;;) {
        ulTaskNotifyTake(pdTRUE, proto == SER_OFF ? pdMS_TO_TICKS(100) : pdMS_TO_TICKS(3));
        if (ser_again) { ser_again = false; ser_configure(proto = ser_proto); }
        if (!ser_open) continue;
        const int64_t now = esp_timer_get_time(); uint8_t f[40]; uint16_t ch[CHANNELS]; const unsigned count = ser_packets; const bool fresh = count != seen, lost = out_lost;
        portENTER_CRITICAL(&out_mux); memcpy(ch, chan, sizeof ch); link_info_t l = ser_link; portEXIT_CRITICAL(&out_mux);
        if (proto >= SER_SBUS) {          // every 9 ms. No frames after a loss: as ELRS' "no pulses"
            if (!lost && now - t_rc >= 9000) { ser_send(f, frame_sbus(ch, !fresh, false, f)); t_rc = now; seen = count; }
        } else {                             // channels with every packet, nothing when packets stop: that is CRSF's failsafe
            if (fresh) { seen = count; ser_send(f, frame_channels(ch, &l, f)); }
            if (now - t_link >= 100000) { t_link = now; if (lost) l.lq = 0; ser_send(f, frame_link(&l, f)); }
        }
    }
}
static void ser_start(void) {
    if (ser_proto == SER_OFF && !ser_task) return;
    out_watch(); ser_again = true;
    if (!ser_task) xTaskCreatePinnedToCore(ser_run, "serial", 3072, NULL, 3, &ser_task, 1);
}
static void ser_load(void) {              // at power-on
    nvs_handle_t h; if (nvs_open("elrs", NVS_READONLY, &h) == ESP_OK) { uint8_t v; if (nvs_get_u8(h, "ser", &v) == ESP_OK && v <= SER_SBUS_INV) ser_proto = v; nvs_close(h); }
    out_load(); ser_start();
}
// TXSER protocol (0 CRSF, 1 inverted CRSF, 2 SBUS, 3 inverted SBUS, -1 off) | TXSER? | TXSERCH? | tests: TXSERLOOP 0/1, TXDEAF ms (as if no packets came)
static bool ser_command(const char *l) {
    int v;
    if (!strcmp(l, "TXSER?")) {
        ELRS_REPLY("TXS serial proto=%d open=%d packets=%u sent=%u loop=%d same=%u wrong=%u lq=%d rssi=%d stack=%u heap=%u\n", ser_proto == SER_OFF ? -1 : ser_proto, (int)ser_open, ser_packets, ser_sent, ser_loop, ser_echo, ser_bad,
            ser_link.lq, ser_link.rssi, ser_task ? (unsigned)uxTaskGetStackHighWaterMark(ser_task) : 0, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)); return true; }
    if (!strcmp(l, "TXSERCH?")) {
        char t[120]; int n = 0; for (int k = 0; k < CHANNELS; k++) n += snprintf(t + n, sizeof t - (size_t)n, " %d", crsf_us(chan[k]));
        ELRS_REPLY("TXS channels us%s armed=%d power=%d hybrid=%d lost=%d\n", t, (int)chan_armed, chan_power, (int)chan_hybrid, (int)out_lost); return true; }
    if (sscanf(l, "TXSERLOOP %d", &v) == 1) { ser_loop = v != 0; ser_echo = ser_bad = 0; ser_again = true; ELRS_REPLY("TXOK loop\n"); return true; }
    if (sscanf(l, "TXDEAF %d", &v) == 1 && v >= 0 && v <= 10000) { ser_deaf = esp_timer_get_time() + v * 1000; ELRS_REPLY("TXOK deaf\n"); return true; }
    if (sscanf(l, "TXSER %d", &v) == 1) {
        if (v < -1 || v > SER_SBUS_INV) { ELRS_REPLY("TXERR protocol\n"); return true; }
        ser_proto = v < 0 ? SER_OFF : (uint8_t)v; ser_start();
        nvs_handle_t h; bool ok = nvs_open("elrs", NVS_READWRITE, &h) == ESP_OK; if (ok) { ok = nvs_set_u8(h, "ser", ser_proto) == ESP_OK && nvs_commit(h) == ESP_OK; nvs_close(h); }
        ELRS_REPLY(ok ? "TXOK saved\n" : "TXERR nvs\n"); return true; }
    return !strncmp(l, "TXOUT", 5) && out_command(l);
}
