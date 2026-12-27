// SPDX-License-Identifier: GPL-3.0-or-later
#include "usb_joystick.h"
#include <stdio.h>
#include <string.h>
#include "esp_check.h"
#include "esp_mac.h"
#include "esp_private/usb_phy.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "soc/rtc_cntl_reg.h"
#include "tusb.h"

bool usb_joy_on;
static joy_report_t last; static bool last_valid;
static unsigned sent, busy;
static TickType_t line_changed; static bool touch_checked = true;
static TaskHandle_t task;

enum { ITF_CDC, ITF_CDC_DATA, ITF_HID, ITF_COUNT };
enum { EP_CDC_NOTIFY = 0x81, EP_CDC_OUT = 0x02, EP_CDC_IN = 0x82, EP_HID = 0x83 };
enum { STR_LANGUAGE, STR_MAKER, STR_PRODUCT, STR_SERIAL, STR_CDC, STR_HID, STR_COUNT };

static const uint8_t hid_descriptor[] = {
    HID_USAGE_PAGE(HID_USAGE_PAGE_DESKTOP), HID_USAGE(HID_USAGE_DESKTOP_JOYSTICK), HID_COLLECTION(HID_COLLECTION_APPLICATION),
        HID_USAGE(HID_USAGE_DESKTOP_X), HID_USAGE(HID_USAGE_DESKTOP_Y), HID_USAGE(HID_USAGE_DESKTOP_Z),
        HID_USAGE(HID_USAGE_DESKTOP_RX), HID_USAGE(HID_USAGE_DESKTOP_RY), HID_USAGE(HID_USAGE_DESKTOP_RZ),
        HID_USAGE(HID_USAGE_DESKTOP_SLIDER), HID_USAGE(HID_USAGE_DESKTOP_SLIDER),
        HID_LOGICAL_MIN(0), HID_LOGICAL_MAX_N(JOY_MAX, 2), HID_REPORT_SIZE(16), HID_REPORT_COUNT(JOY_AXES),
        HID_INPUT(HID_DATA | HID_VARIABLE | HID_ABSOLUTE),
        HID_USAGE_PAGE(HID_USAGE_PAGE_BUTTON), HID_USAGE_MIN(1), HID_USAGE_MAX(8),
        HID_LOGICAL_MIN(0), HID_LOGICAL_MAX(1), HID_REPORT_SIZE(1), HID_REPORT_COUNT(8),
        HID_INPUT(HID_DATA | HID_VARIABLE | HID_ABSOLUTE),
    HID_COLLECTION_END,
};
// Espressif's vendor number and its number for TinyUSB devices with these two classes.
static const tusb_desc_device_t device_descriptor = {
    .bLength = sizeof(tusb_desc_device_t), .bDescriptorType = TUSB_DESC_DEVICE, .bcdUSB = 0x0200,
    .bDeviceClass = TUSB_CLASS_MISC, .bDeviceSubClass = MISC_SUBCLASS_COMMON, .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE, .idVendor = 0x303A, .idProduct = 0x4005, .bcdDevice = 0x0100,
    .iManufacturer = STR_MAKER, .iProduct = STR_PRODUCT, .iSerialNumber = STR_SERIAL, .bNumConfigurations = 1,
};
enum { CONFIG_LENGTH = TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN + TUD_HID_DESC_LEN };
static const uint8_t config_descriptor[] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_COUNT, 0, CONFIG_LENGTH, 0, 500),
    TUD_CDC_DESCRIPTOR(ITF_CDC, STR_CDC, EP_CDC_NOTIFY, 8, EP_CDC_OUT, EP_CDC_IN, 64),
    TUD_HID_DESCRIPTOR(ITF_HID, STR_HID, HID_ITF_PROTOCOL_NONE, sizeof hid_descriptor, EP_HID, CFG_TUD_HID_EP_BUFSIZE, 1),
};

// Called by TinyUSB, all in its task.
const uint8_t *tud_descriptor_device_cb(void) { return (const uint8_t *)&device_descriptor; }
const uint8_t *tud_descriptor_configuration_cb(uint8_t index) { (void)index; return config_descriptor; }
const uint8_t *tud_hid_descriptor_report_cb(uint8_t instance) { (void)instance; return hid_descriptor; }
const uint16_t *tud_descriptor_string_cb(uint8_t index, uint16_t language) {
    static const char *const text[STR_COUNT] = {[STR_MAKER] = "ESP32-S3", [STR_PRODUCT] = "ELRS receiver", [STR_CDC] = "ELRS receiver serial port", [STR_HID] = "ELRS receiver joystick"};
    static uint16_t out[1 + 32]; char serial[13]; int n = 0;
    (void)language;
    if (index == STR_LANGUAGE) out[++n] = 0x0409;
    else {
        if (index >= STR_COUNT) return NULL;
        const char *s = text[index];
        if (index == STR_SERIAL) {
            uint8_t m[6] = {0}; esp_efuse_mac_get_default(m);
            snprintf(serial, sizeof serial, "%02X%02X%02X%02X%02X%02X", m[0], m[1], m[2], m[3], m[4], m[5]); s = serial;
        }
        while (n < 32 && s[n]) { out[n + 1] = (uint8_t)s[n]; n++; }
    }
    out[0] = (uint16_t)(TUSB_DESC_STRING << 8 | (2 * n + 2));
    return out;
}
uint16_t tud_hid_get_report_cb(uint8_t instance, uint8_t id, hid_report_type_t type, uint8_t *data, uint16_t size) {
    (void)instance; (void)id;
    if (type != HID_REPORT_TYPE_INPUT || !last_valid || size < sizeof last) return 0;
    memcpy(data, &last, sizeof last); return sizeof last;
}
void tud_hid_set_report_cb(uint8_t instance, uint8_t id, hid_report_type_t type, const uint8_t *data, uint16_t size) {
    (void)instance; (void)id; (void)type; (void)data; (void)size;
}
void tud_mount_cb(void) { last_valid = false; }          // a new host knows nothing yet
// Port opened with 1200 baud and closed again: the usual sign for "go to the boot loader". Windows sets the speed of the last use for a moment
// whenever a program opens the port, so it counts only if the port is still closed and at 1200 baud after 0.3 s.
void tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts) { (void)itf; (void)dtr; (void)rts; line_changed = xTaskGetTickCount(); touch_checked = false; }
void tud_cdc_line_coding_cb(uint8_t itf, const cdc_line_coding_t *c) { (void)itf; (void)c; line_changed = xTaskGetTickCount(); touch_checked = false; }
static void touch_check(void) {
    if (touch_checked || xTaskGetTickCount() - line_changed < pdMS_TO_TICKS(300)) return;
    touch_checked = true; cdc_line_coding_t c; tud_cdc_get_line_coding(&c);
    if (c.bit_rate == 1200 && !(tud_cdc_get_line_state() & 1)) usb_joy_bootloader();
}

static void usb_task(void *arg) {
    const TaskHandle_t starter = arg;
    // Started here, so that its interrupt also runs on this core: core 0 must record on time.
    const tusb_rhport_init_t init = {.role = TUSB_ROLE_DEVICE, .speed = TUSB_SPEED_FULL};
    ESP_ERROR_CHECK(tusb_init(0, &init) ? ESP_OK : ESP_FAIL);
    xTaskNotifyGive(starter);
    for (;;) { tud_task_ext(20, false); touch_check(); }
}
// Before every restart: tell the host that this device is gone, and give the pins back to the Serial/JTAG unit.
static void usb_stop(void) {
    tud_disconnect(); esp_rom_delay_us(20000);
    CLEAR_PERI_REG_MASK(RTC_CNTL_USB_CONF_REG, RTC_CNTL_SW_HW_USB_PHY_SEL | RTC_CNTL_SW_USB_PHY_SEL);
}
void usb_joy_start(void) {
    static usb_phy_handle_t phy;
    const usb_phy_config_t c = {.controller = USB_PHY_CTRL_OTG, .target = USB_PHY_TARGET_INT, .otg_mode = USB_OTG_MODE_DEVICE, .otg_speed = USB_PHY_SPEED_FULL};
    ESP_ERROR_CHECK(usb_new_phy(&c, &phy));
    // Above the decoder (5), which can compute for milliseconds; a transfer takes microseconds.
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(usb_task, "usb", 3072, xTaskGetCurrentTaskHandle(), 6, &task, 1) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    ESP_ERROR_CHECK(esp_register_shutdown_handler(usb_stop));
    usb_joy_on = true;
}
void usb_joy_bootloader(void) {
    REG_SET_BIT(RTC_CNTL_OPTION1_REG, RTC_CNTL_FORCE_DOWNLOAD_BOOT);
    esp_restart();
}

bool usb_joy_wanted(void) {
    nvs_handle_t h; uint8_t v = 0;
    if (nvs_open("elrs", NVS_READONLY, &h) == ESP_OK) { nvs_get_u8(h, "joy", &v); nvs_close(h); }
    return v == 1;
}
bool usb_joy_store(bool on) {
    nvs_handle_t h; if (nvs_open("elrs", NVS_READWRITE, &h) != ESP_OK) return false;
    const bool ok = nvs_set_u8(h, "joy", on) == ESP_OK && nvs_commit(h) == ESP_OK; nvs_close(h); return ok;
}
bool usb_joy_send(const joy_report_t *r) {
    if (last_valid && !memcmp(r, &last, sizeof last)) return true;
    if (!tud_hid_ready()) { busy++; return false; }
    if (!tud_hid_report(0, r, sizeof *r)) return false;
    last = *r; last_valid = true; sent++; return true;
}
bool usb_joy_known(void) { return last_valid; }
bool usb_joy_connected(void) { return usb_joy_on && tud_mounted(); }
int usb_joy_text(char *h, size_t size) {
    int n = snprintf(h, size, "TXS joystick on=%d connected=%d sent=%u busy=%u stack=%u axes", (int)usb_joy_on, (int)(usb_joy_on && tud_ready()), sent, busy, task ? (unsigned)uxTaskGetStackHighWaterMark(task) : 0);
    for (int k = 0; k < JOY_AXES; k++) n += snprintf(h + n, size - (size_t)n, " %u", last.axis[k]);
    return n + snprintf(h + n, size - (size_t)n, " buttons=%02x\n", last.buttons);
}

int usb_joy_available(void) { return (int)tud_cdc_available(); }
int usb_joy_read(void *data, size_t size) { return tud_cdc_available() ? (int)tud_cdc_read(data, size) : 0; }
// If no program has the port open, old text is dropped for new, so nothing waits for a reader.
int usb_joy_write(const void *data, size_t size) {
    if (!tud_ready()) return (int)size;                 // no host at all
    const int n = (int)tud_cdc_write(data, size); tud_cdc_write_flush(); return n;
}
