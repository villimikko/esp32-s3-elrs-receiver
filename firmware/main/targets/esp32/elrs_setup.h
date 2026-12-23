// SPDX-License-Identifier: GPL-3.0-or-later
/* ELRS binding phrase storage and Wi-Fi setup mode for the ESP-SDR ELRS receiver.
 *
 * UID: same rule as ExpressLRS 4.0 (python/binary_configurator.py, html/binding-panel.js):
 *   uid = md5("-DMY_BINDING_PHRASE=\"" + phrase.trim() + "\"")[0..5]
 *   or 4..6 comma-separated numbers 0..255, left-padded with zeros to 6 bytes.
 * Stored in NVS namespace "elrs", key "uid" (6 bytes). Only bytes 2..5 matter on air (FHSS seed, CRC init).
 *
 * The SDR takes over the Wi-Fi radio, so setup is a separate mode, entered:
 *   - by pressing BOOT (GPIO0) within 2 s after power-up/reset, or
 *   - with the serial command SETUP (sets an NVS flag and restarts).
 * Setup mode: WPA2 Wi-Fi AP "ELRS-SDR-xxxx" (password "expresslrs", as ExpressLRS), page at
 * http://192.168.4.1/, saves the phrase and restarts into receive mode. Leaves after 5 minutes.
 *
 * Serial (receive mode): BIND <phrase or n,n,n,n[,n,n]> | BIND? | BIND - (clear) | SETUP
 * ELRSD accepts "nvs" in place of the UID hex: ELRSD 3000 nvs 250
 */
#pragma once
#ifndef ELRS_REPLY
#define ELRS_REPLY reply
#endif
#include <ctype.h>
#include <stdlib.h>
#include "esp_rom_md5.h"
#include "esp_system.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "nvs.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_attr.h"
#include "esp_rom_sys.h"
/* set before a restart that must skip autorun once (bench tools took over during setup) */
static RTC_NOINIT_ATTR uint32_t elrs_skip_auto;
#define ELRS_SKIP_MAGIC 0x5D1E5A7Eu

static int elrs_uid_from_text(const char *in, uint8_t uid[6]) {
    char t[128]; size_t n = strlen(in);
    while (n && isspace((unsigned char)*in)) { in++; n--; }
    while (n && isspace((unsigned char)in[n - 1])) n--;
    if (n == 0 || n >= sizeof t) return -1;
    memcpy(t, in, n); t[n] = 0;
    /* 4..6 numbers 0..255 separated by commas */
    int vals[6], nv = 0; bool numeric = true; const char *p = t;
    while (*p && numeric) {
        char *e; long v = strtol(p, &e, 10);
        if (e == p || v < 0 || v > 255 || nv == 6) { numeric = false; break; }
        vals[nv++] = (int)v;
        while (*e == ' ') e++;
        if (*e == ',') { e++; while (*e == ' ') e++; }
        else if (*e) { numeric = false; break; }
        p = e;
    }
    if (numeric && nv >= 4) {
        for (int i = 0; i < 6; i++) uid[i] = 0;
        for (int i = 0; i < nv; i++) uid[6 - nv + i] = (uint8_t)vals[i];
        return 1;
    }
    char full[160];
    int fl = snprintf(full, sizeof full, "-DMY_BINDING_PHRASE=\"%s\"", t);
    md5_context_t c; uint8_t dg[16];
    esp_rom_md5_init(&c); esp_rom_md5_update(&c, full, (uint32_t)fl); esp_rom_md5_final(dg, &c);
    memcpy(uid, dg, 6);
    return 0;
}

// Where a key received in bind mode goes, as in ELRS: 0 stays, 1 until power-off, 2 on loan (the old key comes back with "Return Model"), 3 no binding by radio.
static uint8_t bind_store;
static RTC_NOINIT_ATTR struct { uint32_t magic; uint8_t uid[8]; } bind_volatile;
#define BIND_MAGIC 0xB14D0E15u
static bool elrs_uid_load(uint8_t uid[6]) {
    nvs_handle_t h; size_t len = 6;
    if (bind_volatile.magic == BIND_MAGIC && esp_reset_reason() != ESP_RST_POWERON) { memcpy(uid, bind_volatile.uid, 6); return true; }
    if (nvs_open("elrs", NVS_READONLY, &h) != ESP_OK) return false;
    bool ok = nvs_get_blob(h, "uidloan", uid, &len) == ESP_OK && len == 6;
    if (!ok) { len = 6; ok = nvs_get_blob(h, "uid", uid, &len) == ESP_OK && len == 6; }
    nvs_close(h);
    return ok;
}
static bool elrs_uid_store(const uint8_t *uid) {   /* NULL = erase */
    nvs_handle_t h;
    if (nvs_open("elrs", NVS_READWRITE, &h) != ESP_OK) return false;
    esp_err_t e = uid ? nvs_set_blob(h, "uid", uid, 6) : nvs_erase_key(h, "uid");
    if (e == ESP_ERR_NVS_NOT_FOUND) e = ESP_OK;
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
    return e == ESP_OK;
}
static bool elrs_on_loan(void) { nvs_handle_t h; size_t len = 0; if (nvs_open("elrs", NVS_READONLY, &h) != ESP_OK) return false; const bool y = nvs_get_blob(h, "uidloan", NULL, &len) == ESP_OK; nvs_close(h); return y; }
static void elrs_loan_end(void) { nvs_handle_t h; bind_volatile.magic = 0; if (nvs_open("elrs", NVS_READWRITE, &h) != ESP_OK) return; nvs_erase_key(h, "uidloan"); nvs_commit(h); nvs_close(h); }
// Bind mode: 50 Hz on the SYNC channel, fixed checksum start and direction. The radio's "Bind" sends its key there. A restart leads in and out.
static bool bind_run; static volatile bool bind_got; static uint8_t bind_uid[6]; static int64_t bind_end;
static RTC_NOINIT_ATTR uint32_t bind_flag;
static void bind_start(void) { bind_flag = BIND_MAGIC; esp_restart(); }
static bool bind_wanted(void) { const bool y = bind_flag == BIND_MAGIC && esp_reset_reason() == ESP_RST_SW; bind_flag = 0; return y; }
static void bind_packet(const uint8_t *p) {        // from the decoder; p: a checked 8-byte packet
    if (bind_got || (p[1] & 127) != 1 || p[2] != 9) return;
    bind_uid[0] = bind_uid[1] = 0; memcpy(bind_uid + 2, p + 3, 4); __asm__ volatile("memw" ::: "memory"); bind_got = true;
}
static void bind_poll(void) {
    if (!bind_got) { if (esp_timer_get_time() > bind_end) { ELRS_REPLY("TXS bind nothing heard\n"); vTaskDelay(20); esp_restart(); } return; }
    bool ok = true;
    if (bind_store == 1) { memcpy(bind_volatile.uid, bind_uid, 6); bind_volatile.magic = BIND_MAGIC; }
    else if (bind_store == 2) { nvs_handle_t h; ok = nvs_open("elrs", NVS_READWRITE, &h) == ESP_OK; if (ok) { ok = nvs_set_blob(h, "uidloan", bind_uid, 6) == ESP_OK && nvs_commit(h) == ESP_OK; nvs_close(h); } }
    else { elrs_loan_end(); ok = elrs_uid_store(bind_uid); }
    ELRS_REPLY(ok ? "TXS bind done\n" : "TXS bind not saved\n"); vTaskDelay(20); esp_restart();
}
static void elrs_set_setup_flag(uint8_t v) {
    nvs_handle_t h;
    if (nvs_open("elrs", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, "setup", v); nvs_commit(h); nvs_close(h);
}
static bool elrs_take_setup_flag(void) {
    nvs_handle_t h; uint8_t v = 0;
    if (nvs_open("elrs", NVS_READWRITE, &h) != ESP_OK) return false;
    nvs_get_u8(h, "setup", &v);
    if (v) { nvs_set_u8(h, "setup", 0); nvs_commit(h); }
    nvs_close(h);
    return v != 0;
}

/* -------------------------------- web setup ------------------------------------------------ */
static const char ELRS_PAGE_HEAD[] =
    "<!DOCTYPE html><html><head><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'>"
    "<title>ESP32 ELRS-SDR setup</title><style>body{font-family:sans-serif;max-width:28em;margin:2em auto;padding:0 1em}"
    "input{font-size:1.1em;width:100%;box-sizing:border-box;padding:.4em;margin:.3em 0}"
    "button{font-size:1.1em;padding:.5em 1.2em}.m{color:#555;font-size:.9em}</style></head><body>"
    "<h2>ESP32 ELRS-SDR receiver</h2>";
static const char ELRS_PAGE_FORM[] =
    "<form method=post action=/bind><label>Binding phrase<br><input name=phrase autocomplete=off autofocus></label>"
    "<p class=m>Same phrase as on your ExpressLRS transmitter. 4&ndash;6 comma-separated numbers (a raw UID) also work."
    "</p><button type=submit>Save and start receiving</button></form>"
    "<form method=post action=/exit><p><button type=submit>Leave without changes</button></p></form>"
#ifdef ELRS_WIFI_UPDATE
    "<p><a href=/update>Update the program</a></p>"
#endif
    "</body></html>";

static void url_decode(char *s) {
    char *o = s;
    for (; *s; s++) {
        if (*s == '+') *o++ = ' ';
        else if (*s == '%' && isxdigit((unsigned char)s[1]) && isxdigit((unsigned char)s[2])) {
            char hx[3] = {s[1], s[2], 0}; *o++ = (char)strtol(hx, NULL, 16); s += 2;
        } else *o++ = *s;
    }
    *o = 0;
}
static esp_err_t setup_get(httpd_req_t *r) {
    uint8_t u[6]; char st[96];
    if (elrs_uid_load(u)) snprintf(st, sizeof st, "<p>A binding is stored (UID ends %02X%02X).</p>", u[4], u[5]);
    else snprintf(st, sizeof st, "<p><b>No binding stored yet.</b></p>");
    httpd_resp_set_type(r, "text/html");
    httpd_resp_sendstr_chunk(r, ELRS_PAGE_HEAD);
    httpd_resp_sendstr_chunk(r, st);
    httpd_resp_sendstr_chunk(r, ELRS_PAGE_FORM);
    return httpd_resp_sendstr_chunk(r, NULL);
}
static void restart_later(void *a) { vTaskDelay(pdMS_TO_TICKS(1500)); esp_restart(); }
static esp_err_t setup_bind(httpd_req_t *r) {
    char body[256] = {0};
    int len = r->content_len < (int)sizeof body - 1 ? r->content_len : (int)sizeof body - 1, got = 0;
    while (got < len) { int k = httpd_req_recv(r, body + got, len - got); if (k <= 0) break; got += k; }
    body[got] = 0;
    char *v = strstr(body, "phrase=");
    uint8_t u[6]; int kind = -1;
    if (v) { v += 7; char *amp = strchr(v, '&'); if (amp) *amp = 0; url_decode(v); kind = elrs_uid_from_text(v, u); }
    httpd_resp_set_type(r, "text/html");
    httpd_resp_sendstr_chunk(r, ELRS_PAGE_HEAD);
    if (kind < 0 || !elrs_uid_store(u)) {
        httpd_resp_sendstr_chunk(r, "<p><b>Not saved:</b> empty or too long phrase.</p><p><a href=/>Back</a></p></body></html>");
        return httpd_resp_sendstr_chunk(r, NULL);
    }
    char msg[200];
    snprintf(msg, sizeof msg, "<p>Saved (%s, UID ends %02X%02X). Restarting into receive mode; this Wi-Fi network "
             "goes away.</p></body></html>", kind ? "raw UID" : "phrase", u[4], u[5]);
    httpd_resp_sendstr_chunk(r, msg);
    httpd_resp_sendstr_chunk(r, NULL);
    xTaskCreate(restart_later, "rst", 2048, NULL, 5, NULL);
    return ESP_OK;
}
static esp_err_t setup_exit(httpd_req_t *r) {
    httpd_resp_set_type(r, "text/html");
    httpd_resp_sendstr_chunk(r, ELRS_PAGE_HEAD);
    httpd_resp_sendstr_chunk(r, "<p>Restarting into receive mode.</p></body></html>");
    httpd_resp_sendstr_chunk(r, NULL);
    xTaskCreate(restart_later, "rst", 2048, NULL, 5, NULL);
    return ESP_OK;
}

#ifdef ELRS_WIFI_UPDATE
#include "esp_ota_ops.h"
// New program over Wi-Fi. It goes to the other program slot, so this one stays until the new one is complete and its checksum is right. Needs a
// partition table with two slots (partitions_ota.csv).
static const char ELRS_PAGE_UPDATE[] =
    "<!DOCTYPE html><html><head><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'><title>Update</title></head>"
    "<body style='font-family:sans-serif;max-width:28em;margin:2em auto;padding:0 1em'><h2>Update the program</h2><input type=file id=f accept=.bin> "
    "<button onclick=\"let x=document.getElementById('f').files[0];if(x){o.textContent='Sending, do not switch off...';fetch('/update',{method:'POST',body:x})"
    ".then(r=>r.text()).then(t=>o.textContent=t).catch(()=>o.textContent='Connection lost')}\">Update</button><p id=o></p><p><a href=/>Back</a></p></body></html>";
static esp_err_t update_get(httpd_req_t *r) { httpd_resp_set_type(r, "text/html"); return httpd_resp_sendstr(r, ELRS_PAGE_UPDATE); }
static esp_err_t update_fail(httpd_req_t *r, const char *why) { httpd_resp_set_status(r, "400 Bad Request"); httpd_resp_set_hdr(r, "Connection", "close"); httpd_resp_sendstr(r, why); return ESP_FAIL; }
static esp_err_t update_post(httpd_req_t *r) {
    const esp_partition_t *to = esp_ota_get_next_update_partition(NULL); esp_ota_handle_t h = 0; static char b[2048]; esp_app_desc_t d; size_t got = 0; const size_t all = r->content_len;
    enum { HEAD = sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t) };
    if (!to) return update_fail(r, "This board has only one program slot: update it over USB.");
    if (all < 100000 || all > to->size) return update_fail(r, "Not updated: wrong file size.");
    while (got < all) {
        size_t have = 0; const size_t want = all - got < sizeof b ? all - got : sizeof b; int quiet = 0;
        while (have < want) { const int k = httpd_req_recv(r, b + have, want - have); if (k == HTTPD_SOCK_ERR_TIMEOUT && ++quiet < 4) continue; if (k <= 0) { if (h) esp_ota_abort(h); return ESP_FAIL; } have += (size_t)k; quiet = 0; }
        if (!got) {         // the first piece names chip and program
            const esp_image_header_t *i = (const void *)b; memcpy(&d, b + HEAD, sizeof d);
            if (i->magic != ESP_IMAGE_HEADER_MAGIC || i->chip_id != CONFIG_IDF_FIRMWARE_CHIP_ID || d.magic_word != ESP_APP_DESC_MAGIC_WORD || strncmp(d.project_name, esp_app_get_description()->project_name, sizeof d.project_name))
                return update_fail(r, "Not updated: this is not a program for this receiver.");
            if (esp_ota_begin(to, all, &h) != ESP_OK) return update_fail(r, "Not updated: flash error.");
        }
        if (esp_ota_write(h, b, have) != ESP_OK) { esp_ota_abort(h); return update_fail(r, "Not updated: flash error."); }
        got += have;
    }
    if (esp_ota_end(h) != ESP_OK || esp_ota_set_boot_partition(to) != ESP_OK) return update_fail(r, "Not updated: the file is damaged.");
    httpd_resp_sendstr(r, "Updated. Restarting."); xTaskCreate(restart_later, "rst", 2048, NULL, 5, NULL); return ESP_OK;
}
#endif

/* Never returns: serves the setup page, restarts after saving or after 5 minutes. */
static void elrs_setup_run(void) {
#ifdef ELRS_SETUP_EXTRA_HEAP
    esp_err_t he = ELRS_SETUP_EXTRA_HEAP();   /* platform: lend SDR-reserved SRAM to the heap (setup restarts afterwards) */
    esp_rom_printf("SETUPDBG heap_add=%d free=%u\n", (int)he, (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT));
#endif
    ESP_ERROR_CHECK(esp_netif_init());
    esp_rom_printf("SETUPDBG netif ok\n");
    esp_netif_create_default_wifi_ap();
    esp_rom_printf("SETUPDBG ap netif ok\n");
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    esp_rom_printf("SETUPDBG wifi init ok\n");
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    uint8_t mac[6]; esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    wifi_config_t ap = {0};
    int sl = snprintf((char *)ap.ap.ssid, sizeof ap.ap.ssid, "ELRS-SDR-%02X%02X", mac[4], mac[5]);
    ap.ap.ssid_len = (uint8_t)sl;
    strcpy((char *)ap.ap.password, "expresslrs");
    ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
    ap.ap.max_connection = 2;
    ap.ap.channel = 6;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_max_tx_power(34);       // 8.5 dBm is enough for a phone next to it
    esp_rom_printf("SETUPDBG wifi start ok\n");
    httpd_handle_t srv = NULL;
    httpd_config_t hc = HTTPD_DEFAULT_CONFIG();
    ESP_ERROR_CHECK(httpd_start(&srv, &hc));
    httpd_uri_t g = {.uri = "/", .method = HTTP_GET, .handler = setup_get};
    httpd_uri_t b = {.uri = "/bind", .method = HTTP_POST, .handler = setup_bind};
    httpd_uri_t x = {.uri = "/exit", .method = HTTP_POST, .handler = setup_exit};
    httpd_register_uri_handler(srv, &g); httpd_register_uri_handler(srv, &b); httpd_register_uri_handler(srv, &x);
#ifdef ELRS_WIFI_UPDATE
    const httpd_uri_t ug = {.uri = "/update", .method = HTTP_GET, .handler = update_get}, up = {.uri = "/update", .method = HTTP_POST, .handler = update_post};
    httpd_register_uri_handler(srv, &ug); httpd_register_uri_handler(srv, &up);
#endif
    {
        wifi_mode_t md; esp_wifi_get_mode(&md); uint8_t prim; wifi_second_chan_t sec; esp_wifi_get_channel(&prim, &sec);
        int8_t pw = 0; esp_wifi_get_max_tx_power(&pw);
        esp_rom_printf("SETUPDBG httpd ok mode=%d ch=%u maxpwr=%d ssid=%s\n", (int)md, prim, pw, (char *)ap.ap.ssid);
    }
    printf("SETUP ap=%s pass=expresslrs url=http://192.168.4.1/\n", (char *)ap.ap.ssid);
    fflush(stdout);
    /* serial input = bench tools: restart into the command server without autorun */
#ifdef ELRS_SETUP_PENDING
    for (int i = 0; i < 5 * 60 * 10; i++) {
        if (ELRS_SETUP_PENDING()) { elrs_skip_auto = ELRS_SKIP_MAGIC; esp_restart(); }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
#else
    uart_driver_install(UART_NUM_0, 1024, 0, 0, NULL, 0);
    uart_set_baudrate(UART_NUM_0, CONFIG_ESP_SDR_UART_BAUD);
    for (int i = 0; i < 5 * 60 * 10; i++) {
        size_t pending = 0;
        uart_get_buffered_data_len(UART_NUM_0, &pending);
        if (pending) { elrs_skip_auto = ELRS_SKIP_MAGIC; esp_restart(); }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
#endif
    esp_restart();   /* nobody configured it: back to receive mode (and setup again if still no link) */
}

/* Called first in app_main after NVS init: decides whether to enter setup mode. */
static void elrs_setup_check(void) {
    bool flag = elrs_take_setup_flag();
    gpio_config_t io = {.pin_bit_mask = 1ull << 0, .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE};
    gpio_config(&io);
    bool pressed = false;
    if (!flag) {
        printf("ELRS press BOOT within 2 s for Wi-Fi setup\n"); fflush(stdout);
        for (int i = 0; i < 200 && !pressed; i++) { if (!gpio_get_level(GPIO_NUM_0)) pressed = true; vTaskDelay(pdMS_TO_TICKS(10)); }
    }
    gpio_reset_pin(GPIO_NUM_0);
    if (flag || pressed) elrs_setup_run();
}

static bool elrs_setup_command(const char *line) {
    if (!strcmp(line, "SETUP")) { ELRS_REPLY("OK restarting into Wi-Fi setup\n"); elrs_set_setup_flag(1); vTaskDelay(20); esp_restart(); }
    if (!strcmp(line, "BIND?")) {
        uint8_t u[6];
        if (elrs_uid_load(u)) ELRS_REPLY("BIND uid=%02x%02x%02x%02x%02x%02x\n", u[0], u[1], u[2], u[3], u[4], u[5]);
        else ELRS_REPLY("BIND none\n");
        return true;
    }
    if (!strcmp(line, "BIND -")) { elrs_loan_end(); ELRS_REPLY(elrs_uid_store(NULL) ? "OK cleared\n" : "ERR nvs\n"); return true; }
    if (!strcmp(line, "BINDMODE")) { ELRS_REPLY("OK bind mode for 60 s\n"); vTaskDelay(20); bind_start(); }
    if (!strncmp(line, "BIND ", 5)) {
        uint8_t u[6]; int k = elrs_uid_from_text(line + 5, u);
        if (k < 0) { ELRS_REPLY("ERR phrase\n"); return true; }
        elrs_loan_end(); if (!elrs_uid_store(u)) { ELRS_REPLY("ERR nvs\n"); return true; }
        ELRS_REPLY("OK %s uid=%02x%02x%02x%02x%02x%02x\n", k ? "raw" : "phrase", u[0], u[1], u[2], u[3], u[4], u[5]);
        return true;
    }
    return false;
}
