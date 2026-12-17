/*
 * kbm_pc_raw.bin — Standalone PS4 FW 11.02 Payload (Scene-Collective ps4-payload-sdk)
 * 1) Cleanly stops any active KBM-PS4 daemon & disables its mouse settings in /data/kbm/config.ini
 * 2) Uses completely separate PC Mouse config & bindings at /data/kbm_pc_raw/mouse.ini
 * 3) Drives USB Mouse + Keyboard directly into a Virtual DualShock 4 @ 250Hz (1:1 PC feel)
 * 4) Shift + PageUp / PageDown adjusts Sensitivity from Level 1 to Level 10 with PS4 toast
 * 5) Ctrl + Alt + End exits payload cleanly and restores USB devices
 */

#include "ps4.h"
#include "pc_translator.h"

#define PC_RAW_DIR        "/data/kbm_pc_raw"
#define PC_RAW_INI        "/data/kbm_pc_raw/mouse.ini"
#define PC_RAW_CMD        "/data/kbm_pc_raw/command"
#define PC_RAW_STATUS     "/data/kbm_pc_raw/status"

#define KBM_INI_PATH      "/data/kbm/config.ini"
#define KBM_INI_BACKUP    "/data/kbm/config.ini.pcraw.bak"
#define KBM_CMD_PATH      "/data/kbm/command"
#define KBM_STATUS_PATH   "/data/kbm/status"

#define MAX_USB_DEVS      8
#define POLL_US           4000

// USB HID Keycodes
#define HID_KEY_A         0x04
#define HID_KEY_D         0x07
#define HID_KEY_S         0x16
#define HID_KEY_W         0x1A
#define HID_KEY_E         0x08
#define HID_KEY_Q         0x14
#define HID_KEY_R         0x15
#define HID_KEY_C         0x06
#define HID_KEY_F         0x09
#define HID_KEY_G         0x0A
#define HID_KEY_V         0x19
#define HID_KEY_1         0x1E
#define HID_KEY_2         0x1F
#define HID_KEY_3         0x20
#define HID_KEY_4         0x21
#define HID_KEY_ENTER     0x28
#define HID_KEY_ESC       0x29
#define HID_KEY_TAB       0x2B
#define HID_KEY_SPACE     0x2C
#define HID_KEY_PAGEUP    0x4B
#define HID_KEY_END       0x4D
#define HID_KEY_PAGEDOWN  0x4E
#define HID_KEY_RIGHT     0x4F
#define HID_KEY_LEFT      0x50
#define HID_KEY_DOWN      0x51
#define HID_KEY_UP        0x52

#define HID_MOD_LCTRL     0x01
#define HID_MOD_LSHIFT    0x02
#define HID_MOD_LALT      0x04
#define HID_MOD_RCTRL     0x10
#define HID_MOD_RSHIFT    0x20
#define HID_MOD_RALT      0x40

#define DS4_BTN_L3        (1u << 1)
#define DS4_BTN_R3        (1u << 2)
#define DS4_BTN_OPTIONS   (1u << 3)
#define DS4_BTN_DPAD_UP   (1u << 4)
#define DS4_BTN_DPAD_RT   (1u << 5)
#define DS4_BTN_DPAD_DN   (1u << 6)
#define DS4_BTN_DPAD_LT   (1u << 7)
#define DS4_BTN_L2        (1u << 8)
#define DS4_BTN_R2        (1u << 9)
#define DS4_BTN_L1        (1u << 10)
#define DS4_BTN_R1        (1u << 11)
#define DS4_BTN_TRIANGLE  (1u << 12)
#define DS4_BTN_CIRCLE    (1u << 13)
#define DS4_BTN_CROSS     (1u << 14)
#define DS4_BTN_SQUARE    (1u << 15)
#define DS4_BTN_PS        (1u << 16)
#define DS4_BTN_TOUCHPAD  (1u << 20)

typedef struct {
    uint8_t up;
    uint8_t down;
    uint8_t left;
    uint8_t right;
    uint8_t cross;
    uint8_t circle;
    uint8_t square;
    uint8_t triangle;
    uint8_t l1;
    uint8_t r1;
    uint8_t l2_key;
    uint8_t r2_key;
    uint8_t l3;
    uint8_t r3;
    uint8_t options;
    uint8_t touchpad;
    uint8_t dpad_up;
    uint8_t dpad_down;
    uint8_t dpad_left;
    uint8_t dpad_right;
    uint8_t ps_btn;
} PcKeyBindings;

typedef struct {
    uint8_t  buttons[3];
    uint8_t  lx;
    uint8_t  ly;
    uint8_t  rx;
    uint8_t  ry;
    uint8_t  l2;
    uint8_t  r2;
    uint8_t  reserved[24];
} VirtualPadInput;

typedef struct {
    uint8_t  used;
    uint8_t  is_mouse;
    uint8_t  is_keyboard;
    uint8_t  iface;
    uint8_t  ep_in;
    uint16_t max_pkt;
    uint16_t vid;
    uint16_t pid;
    libusb_device_handle* handle;
    // HID mouse report layout parsed from descriptor
    int      btn_bit_off;
    int      btn_bit_len;
    int      x_bit_off;
    int      x_bit_len;
    int      y_bit_off;
    int      y_bit_len;
    int      has_report_id;
    uint8_t  report_id;
} UsbHidDevice;

// Extra libSceUsbd functions resolved dynamically
static int (*fn_sceUsbdDetachKernelDriver)(libusb_device_handle* dev, int iface) = NULL;
static int (*fn_sceUsbdAttachKernelDriver)(libusb_device_handle* dev, int iface) = NULL;
static int (*fn_sceUsbdClaimInterface)(libusb_device_handle* dev, int iface) = NULL;
static int (*fn_sceUsbdReleaseInterface)(libusb_device_handle* dev, int iface) = NULL;

// Virtual DualShock 4 + MBus + HidControl functions
static int (*fn_scePadVirtualDeviceAddDevice)(int type, void* param) = NULL;
static int (*fn_scePadVirtualDeviceDeleteDevice)(int handle) = NULL;
static int (*fn_scePadVirtualDeviceInsertData)(int handle, void* data, int len) = NULL;
static int (*fn_sceMbusBindDeviceWithUserId)(int dev_id, int user_id, int unk) = NULL;
static int (*fn_sceHidControlDisconnectDevice)(int dev_id) = NULL;
static int (*fn_sceUserServiceGetInitialUser)(int32_t* user_id) = NULL;

// Zero-initialized runtime state (.bss only -> safe flat binary layout)
static PcMouseConfig  g_cfg;
static PcMouseState   g_mouse_state;
static PcKeyBindings  g_keys;
static UsbHidDevice   g_usb_devs[MAX_USB_DEVS];
static ScePthreadMutex g_usb_lock;
static volatile int   g_running = 0;
static int            g_vpad_handle = -1;
static int            g_pgup_prev = 0;
static int            g_pgdn_prev = 0;

static void send_ps4_toast(const char* msg) {
    if (!g_cfg.show_notify) return;
    SceNotificationRequest noti;
    memset(&noti, 0, sizeof(noti));
    noti.type = 0;
    noti.unk3 = 0;
    noti.use_icon_image_uri = 1;
    noti.target_id = -1;
    snprintf_s(noti.uri, sizeof(noti.uri), "cxml://psnotification/tex_icon_system");
    snprintf_s(noti.message, sizeof(noti.message), "%s", msg);
    sceKernelSendNotificationRequest(0, &noti, sizeof(noti), 0);
}

static void init_defaults(void) {
    memset(&g_cfg, 0, sizeof(g_cfg));
    g_cfg.sens_level       = 4;
    g_cfg.sensitivity      = pc_sensitivity_from_level(4);
    g_cfg.ads_multiplier   = 0.75f;
    g_cfg.anti_deadzone    = 0.13f;
    g_cfg.curve_inversion  = 2.05f;
    g_cfg.yx_ratio         = 1.00f;
    g_cfg.dpi_reference    = 800.0f;
    g_cfg.max_turn_boost   = 1.00f;
    g_cfg.axial_deadzone   = 0;
    g_cfg.smoothing_ms     = 0.0f;
    g_cfg.override_kbm_ps4 = 1;
    g_cfg.preserve_kbm_kb  = 1;
    g_cfg.show_notify      = 1;
    g_cfg.save_on_hotkey   = 1;

    memset(&g_mouse_state, 0, sizeof(g_mouse_state));

    // Standard FPS WASD + PS4 DualShock 4 mapping (fully editable in /data/kbm_pc_raw/mouse.ini)
    memset(&g_keys, 0, sizeof(g_keys));
    g_keys.up         = HID_KEY_W;
    g_keys.down       = HID_KEY_S;
    g_keys.left       = HID_KEY_A;
    g_keys.right      = HID_KEY_D;
    g_keys.cross      = HID_KEY_SPACE;
    g_keys.circle     = HID_KEY_C;
    g_keys.square     = HID_KEY_R;
    g_keys.triangle   = HID_KEY_1;
    g_keys.l1         = HID_KEY_Q;
    g_keys.r1         = HID_KEY_E;
    g_keys.l3         = 0xE1; // Left Shift (Sprint) via modifier bit or key
    g_keys.r3         = HID_KEY_V;
    g_keys.options    = HID_KEY_ESC;
    g_keys.touchpad   = HID_KEY_TAB;
    g_keys.dpad_up    = HID_KEY_UP;
    g_keys.dpad_down  = HID_KEY_DOWN;
    g_keys.dpad_left  = HID_KEY_LEFT;
    g_keys.dpad_right = HID_KEY_RIGHT;
    g_keys.ps_btn     = HID_KEY_G;
}

static int file_present(const char* path) {
    struct stat st;
    return (stat(path, &st) == 0);
}

static void write_whole_file(const char* path, const char* data, size_t len) {
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0777);
    if (fd >= 0) {
        write(fd, data, len);
        close(fd);
    }
}

static int read_whole_file(const char* path, char* buf, size_t max_len) {
    int fd = open(path, O_RDONLY, 0);
    if (fd < 0) return -1;
    ssize_t n = read(fd, buf, max_len - 1);
    close(fd);
    if (n < 0) return -1;
    buf[n] = '\0';
    return (int)n;
}

static void parse_float_key(const char* line, const char* key, float* out) {
    size_t klen = strlen(key);
    if (strncmp(line, key, klen) == 0 && line[klen] == '=') {
        *out = (float)atof(line + klen + 1);
    }
}

static void parse_int_key(const char* line, const char* key, int* out) {
    size_t klen = strlen(key);
    if (strncmp(line, key, klen) == 0 && line[klen] == '=') {
        *out = atoi(line + klen + 1);
    }
}

static void parse_u8_key(const char* line, const char* key, uint8_t* out) {
    size_t klen = strlen(key);
    if (strncmp(line, key, klen) == 0 && line[klen] == '=') {
        int val = (int)strtol(line + klen + 1, NULL, 0);
        if (val >= 0 && val <= 255) *out = (uint8_t)val;
    }
}

static void save_independent_ini(void) {
    mkdir(PC_RAW_DIR, 0777);
    char buf[2048];
    int n = snprintf_s(
        buf, sizeof(buf),
        "# Separate PC Mouse Engine Config (isolated from KBM-PS4)\n"
        "# Hotkeys: Shift + PageUp (Up, Max 10) | Shift + PageDown (Down, Min 1)\n"
        "# Exit payload: Ctrl + Alt + End\n\n"
        "[pc_mouse]\n"
        "sens_level=%d\n"
        "sensitivity=%.2f\n"
        "ads_multiplier=%.2f\n"
        "anti_deadzone=%.2f\n"
        "curve_inversion=%.2f\n"
        "yx_ratio=%.2f\n"
        "dpi_reference=%.0f\n"
        "max_turn_boost=%.2f\n"
        "axial_deadzone=%d\n"
        "smoothing_ms=%.1f\n"
        "override_kbm_ps4=%d\n"
        "show_notify=%d\n"
        "save_on_hotkey=%d\n\n"
        "[bindings]\n"
        "stick_up=0x%02x\nstick_down=0x%02x\nstick_left=0x%02x\nstick_right=0x%02x\n"
        "cross=0x%02x\ncircle=0x%02x\nsquare=0x%02x\ntriangle=0x%02x\n"
        "l1=0x%02x\nr1=0x%02x\nl3=0x%02x\nr3=0x%02x\n"
        "options=0x%02x\ntouchpad=0x%02x\n"
        "dpad_up=0x%02x\ndpad_down=0x%02x\ndpad_left=0x%02x\ndpad_right=0x%02x\n",
        g_cfg.sens_level, g_cfg.sensitivity, g_cfg.ads_multiplier,
        g_cfg.anti_deadzone, g_cfg.curve_inversion, g_cfg.yx_ratio,
        g_cfg.dpi_reference, g_cfg.max_turn_boost, g_cfg.axial_deadzone,
        g_cfg.smoothing_ms, g_cfg.override_kbm_ps4, g_cfg.show_notify,
        g_cfg.save_on_hotkey,
        g_keys.up, g_keys.down, g_keys.left, g_keys.right,
        g_keys.cross, g_keys.circle, g_keys.square, g_keys.triangle,
        g_keys.l1, g_keys.r1, g_keys.l3, g_keys.r3,
        g_keys.options, g_keys.touchpad,
        g_keys.dpad_up, g_keys.dpad_down, g_keys.dpad_left, g_keys.dpad_right
    );
    if (n > 0) {
        write_whole_file(PC_RAW_INI, buf, (size_t)n);
    }
}

static void load_independent_ini(void) {
    char buf[2048];
    if (read_whole_file(PC_RAW_INI, buf, sizeof(buf)) <= 0) {
        save_independent_ini();
        return;
    }

    char* p = buf;
    while (p && *p) {
        char* nl = strchr(p, '\n');
        if (nl) *nl = '\0';
        while (*p == ' ' || *p == '\t' || *p == '\r') p++;
        if (*p != '#' && *p != ';' && *p != '[' && *p != '\0') {
            parse_int_key(p, "sens_level", &g_cfg.sens_level);
            parse_float_key(p, "ads_multiplier", &g_cfg.ads_multiplier);
            parse_float_key(p, "anti_deadzone", &g_cfg.anti_deadzone);
            parse_float_key(p, "curve_inversion", &g_cfg.curve_inversion);
            parse_float_key(p, "yx_ratio", &g_cfg.yx_ratio);
            parse_float_key(p, "dpi_reference", &g_cfg.dpi_reference);
            parse_float_key(p, "max_turn_boost", &g_cfg.max_turn_boost);
            parse_int_key(p, "axial_deadzone", &g_cfg.axial_deadzone);
            parse_float_key(p, "smoothing_ms", &g_cfg.smoothing_ms);
            parse_int_key(p, "override_kbm_ps4", &g_cfg.override_kbm_ps4);
            parse_int_key(p, "show_notify", &g_cfg.show_notify);
            parse_int_key(p, "save_on_hotkey", &g_cfg.save_on_hotkey);

            parse_u8_key(p, "stick_up", &g_keys.up);
            parse_u8_key(p, "stick_down", &g_keys.down);
            parse_u8_key(p, "stick_left", &g_keys.left);
            parse_u8_key(p, "stick_right", &g_keys.right);
            parse_u8_key(p, "cross", &g_keys.cross);
            parse_u8_key(p, "circle", &g_keys.circle);
            parse_u8_key(p, "square", &g_keys.square);
            parse_u8_key(p, "triangle", &g_keys.triangle);
            parse_u8_key(p, "l1", &g_keys.l1);
            parse_u8_key(p, "r1", &g_keys.r1);
            parse_u8_key(p, "l3", &g_keys.l3);
            parse_u8_key(p, "r3", &g_keys.r3);
            parse_u8_key(p, "options", &g_keys.options);
            parse_u8_key(p, "touchpad", &g_keys.touchpad);
            parse_u8_key(p, "dpad_up", &g_keys.dpad_up);
            parse_u8_key(p, "dpad_down", &g_keys.dpad_down);
            parse_u8_key(p, "dpad_left", &g_keys.dpad_left);
            parse_u8_key(p, "dpad_right", &g_keys.dpad_right);
        }
        p = nl ? (nl + 1) : NULL;
    }

    g_cfg.sens_level = pc_clamp_sens_level(g_cfg.sens_level);
    g_cfg.sensitivity = pc_sensitivity_from_level(g_cfg.sens_level);
}

static void stop_and_neutralize_kbm_ps4(void) {
    // 1. Stop active KBM-PS4 daemon cleanly if running
    if (file_present(KBM_STATUS_PATH)) {
        write_whole_file(KBM_CMD_PATH, "stop\n", 5);
        for (int i = 0; i < 15; i++) {
            sceKernelUsleep(100000);
            if (!file_present(KBM_STATUS_PATH)) break;
        }
    }

    if (!g_cfg.override_kbm_ps4) return;

    // 2. Neutralize mouse translation inside KBM-PS4's config file
    char orig[2048];
    int len = read_whole_file(KBM_INI_PATH, orig, sizeof(orig));
    if (len > 0 && !file_present(KBM_INI_BACKUP)) {
        write_whole_file(KBM_INI_BACKUP, orig, (size_t)len);
    }

    // Rewrite clean neutral mouse settings for KBM-PS4 so its analog stick mouse stays disabled
    const char* neutral_kbm =
        "# Neutralized by kbm_pc_raw.bin (original saved to config.ini.pcraw.bak)\n"
        "# Mouse handling is now exclusively controlled by /data/kbm_pc_raw/mouse.ini\n"
        "mouse_to_game=1\n"
        "cm_per_360=999.0\n"
        "smoothing_ms=0.0\n"
        "carry_ms=0.0\n"
        "stick_deadzone=0.0\n\n"
        "[mouse]\n"
        "enabled=0\n"
        "sensitivity=0.0\n\n"
        "[keyboard]\n"
        "enabled=1\n";
    mkdir("/data/kbm", 0777);
    write_whole_file(KBM_INI_PATH, neutral_kbm, strlen(neutral_kbm));
}

// Parse USB HID Report Descriptor to extract Mouse Buttons, X, Y offsets
static void parse_hid_mouse_descriptor(const uint8_t* desc, int len, UsbHidDevice* dev) {
    // Fallback boot-mouse layout: 3 bytes (buttons:8, dx:8, dy:8)
    dev->btn_bit_off = 0;
    dev->btn_bit_len = 8;
    dev->x_bit_off   = 8;
    dev->x_bit_len   = 8;
    dev->y_bit_off   = 16;
    dev->y_bit_len   = 8;
    dev->has_report_id = 0;
    dev->report_id     = 0;

    if (!desc || len <= 0) return;

    int report_size = 8;
    int report_count = 1;
    int usage_page = 0;
    int usages[16];
    int usage_n = 0;
    int bit_off = 0;
    int found_x = 0, found_y = 0, found_btn = 0;

    int i = 0;
    while (i < len) {
        uint8_t prefix = desc[i++];
        if (prefix == 0xFE) {
            if (i >= len) break;
            i += 2 + desc[i];
            continue;
        }
        int sz = prefix & 0x03;
        if (sz == 3) sz = 4;
        if (i + sz > len) break;

        uint32_t val = 0;
        for (int b = 0; b < sz; b++) {
            val |= ((uint32_t)desc[i + b]) << (b * 8);
        }
        i += sz;

        uint8_t tag  = (prefix >> 4) & 0x0F;
        uint8_t type = (prefix >> 2) & 0x03;

        if (type == 1) { // Global
            if (tag == 0) usage_page = (int)val;
            else if (tag == 7) report_size = (int)val;
            else if (tag == 8) {
                dev->has_report_id = 1;
                dev->report_id = (uint8_t)val;
                bit_off = 8;
            }
            else if (tag == 9) report_count = (int)val;
        } else if (type == 2) { // Local
            if (tag == 0 && usage_n < 16) usages[usage_n++] = (int)val;
        } else if (type == 0) { // Main
            if (tag == 8) { // Input
                if (!(val & 0x01)) { // non-constant
                    if (usage_page == 0x09 && !found_btn) { // Button page
                        dev->btn_bit_off = bit_off;
                        dev->btn_bit_len = report_size * report_count;
                        found_btn = 1;
                    } else if (usage_page == 0x01) { // Generic Desktop
                        for (int u = 0; u < report_count && u < usage_n; u++) {
                            if (usages[u] == 0x30 && !found_x) {
                                dev->x_bit_off = bit_off + u * report_size;
                                dev->x_bit_len = report_size;
                                found_x = 1;
                            } else if (usages[u] == 0x31 && !found_y) {
                                dev->y_bit_off = bit_off + u * report_size;
                                dev->y_bit_len = report_size;
                                found_y = 1;
                            }
                        }
                    }
                }
                bit_off += report_size * report_count;
            }
            usage_n = 0;
        }
    }
}

static int32_t extract_bits_signed(const uint8_t* pkt, int pkt_len, int bit_off, int bit_len) {
    if (bit_len <= 0 || bit_len > 24 || (bit_off + bit_len) > (pkt_len * 8)) return 0;
    uint32_t raw = 0;
    for (int b = 0; b < bit_len; b++) {
        int byte_i = (bit_off + b) >> 3;
        int bit_i  = (bit_off + b) & 7;
        if ((pkt[byte_i] >> bit_i) & 1) {
            raw |= (1u << b);
        }
    }
    uint32_t sign_bit = 1u << (bit_len - 1);
    if (raw & sign_bit) {
        return (int32_t)(raw | (~((1u << bit_len) - 1u)));
    }
    return (int32_t)raw;
}

static uint32_t extract_bits_unsigned(const uint8_t* pkt, int pkt_len, int bit_off, int bit_len) {
    if (bit_len <= 0 || bit_len > 24 || (bit_off + bit_len) > (pkt_len * 8)) return 0;
    uint32_t raw = 0;
    for (int b = 0; b < bit_len; b++) {
        int byte_i = (bit_off + b) >> 3;
        int bit_i  = (bit_off + b) & 7;
        if ((pkt[byte_i] >> bit_i) & 1) {
            raw |= (1u << b);
        }
    }
    return raw;
}

static int is_device_tracked(uint16_t vid, uint16_t pid, uint8_t iface) {
    for (int i = 0; i < MAX_USB_DEVS; i++) {
        if (g_usb_devs[i].used && g_usb_devs[i].vid == vid &&
            g_usb_devs[i].pid == pid && g_usb_devs[i].iface == iface) {
            return 1;
        }
    }
    return 0;
}

static void scan_usb_hid_devices(void) {
    libusb_device** list = NULL;
    ssize_t cnt = sceUsbdGetDeviceList(&list);
    if (cnt <= 0 || !list) return;

    for (ssize_t i = 0; i < cnt; i++) {
        libusb_device_descriptor desc;
        if (sceUsbdGetDeviceDescriptor(list[i], &desc) != 0) continue;

        struct libusb_config_descriptor* cfg = NULL;
        if (sceUsbdGetActiveConfigDescriptor(list[i], &cfg) != 0 || !cfg) continue;

        for (int ifc = 0; ifc < cfg->bNumInterfaces; ifc++) {
            const struct libusb_interface_descriptor* alt = &cfg->interface[ifc].altsetting[0];
            if (alt->bInterfaceClass != LIBUSB_CLASS_HID) continue;

            int is_kb = (alt->bInterfaceProtocol == 1);
            int is_mouse = (alt->bInterfaceProtocol == 2);
            if (!is_kb && !is_mouse) continue;

            uint8_t ep_in = 0;
            uint16_t max_pkt = 8;
            for (int e = 0; e < alt->bNumEndpoints; e++) {
                if ((alt->endpoint[e].bEndpointAddress & 0x80) == LIBUSB_ENDPOINT_IN &&
                    (alt->endpoint[e].bmAttributes & 0x03) == LIBUSB_TRANSFER_TYPE_INTERRUPT) {
                    ep_in = alt->endpoint[e].bEndpointAddress;
                    max_pkt = alt->endpoint[e].wMaxPacketSize;
                    if (max_pkt > 64) max_pkt = 64;
                    break;
                }
            }
            if (!ep_in) continue;

            scePthreadMutexLock(&g_usb_lock);
            int already = is_device_tracked(desc.idVendor, desc.idProduct, alt->bInterfaceNumber);
            scePthreadMutexUnlock(&g_usb_lock);
            if (already) continue;

            libusb_device_handle* handle = NULL;
            if (sceUsbdOpen(list[i], &handle) != 0 || !handle) continue;

            if (fn_sceUsbdDetachKernelDriver) {
                fn_sceUsbdDetachKernelDriver(handle, alt->bInterfaceNumber);
            }
            if (fn_sceUsbdClaimInterface &&
                fn_sceUsbdClaimInterface(handle, alt->bInterfaceNumber) != 0) {
                sceUsbdClose(handle);
                continue;
            }

            if (is_kb) {
                // Force HID Boot Protocol on keyboard for deterministic 8-byte key reports
                sceUsbdControlTransfer(handle, 0x21, 0x0B, 0, alt->bInterfaceNumber, NULL, 0, 500);
            }

            UsbHidDevice dev;
            memset(&dev, 0, sizeof(dev));
            dev.used        = 1;
            dev.is_mouse    = (uint8_t)is_mouse;
            dev.is_keyboard = (uint8_t)is_kb;
            dev.iface       = alt->bInterfaceNumber;
            dev.ep_in       = ep_in;
            dev.max_pkt     = max_pkt;
            dev.vid         = desc.idVendor;
            dev.pid         = desc.idProduct;
            dev.handle      = handle;

            if (is_mouse) {
                uint8_t rdesc[256];
                int rlen = sceUsbdControlTransfer(
                    handle, 0x81, 0x06, 0x2200, alt->bInterfaceNumber,
                    rdesc, sizeof(rdesc), 500
                );
                parse_hid_mouse_descriptor(rdesc, rlen, &dev);
            }

            scePthreadMutexLock(&g_usb_lock);
            int stored = 0;
            for (int slot = 0; slot < MAX_USB_DEVS; slot++) {
                if (!g_usb_devs[slot].used) {
                    g_usb_devs[slot] = dev;
                    stored = 1;
                    break;
                }
            }
            scePthreadMutexUnlock(&g_usb_lock);

            if (!stored) {
                if (fn_sceUsbdReleaseInterface) fn_sceUsbdReleaseInterface(handle, alt->bInterfaceNumber);
                sceUsbdClose(handle);
            }
        }
        sceUsbdFreeConfigDescriptor(cfg);
    }

    sceUsbdFreeDeviceList(list, 1);
}

static void* usb_rescan_thread(void* arg) {
    (void)arg;
    while (g_running) {
        scan_usb_hid_devices();
        sceKernelUsleep(2000000);
    }
    return NULL;
}

static int init_virtual_ds4(void) {
    int pad_mod = sceKernelLoadStartModule("libScePad.sprx", 0, NULL, 0, 0, 0);
    int mbus_mod = sceKernelLoadStartModule("libSceMbus.sprx", 0, NULL, 0, 0, 0);
    int hidc_mod = sceKernelLoadStartModule("libSceHidControl.sprx", 0, NULL, 0, 0, 0);
    int usr_mod  = sceKernelLoadStartModule("/system/common/lib/libSceUserService.sprx", 0, NULL, 0, 0, 0);
    int usbd_mod = sceKernelLoadStartModule("libSceUsbd.sprx", 0, NULL, 0, 0, 0);

    if (pad_mod > 0) {
        getFunctionAddressByName(pad_mod, "scePadVirtualDeviceAddDevice", &fn_scePadVirtualDeviceAddDevice);
        getFunctionAddressByName(pad_mod, "scePadVirtualDeviceDeleteDevice", &fn_scePadVirtualDeviceDeleteDevice);
        getFunctionAddressByName(pad_mod, "scePadVirtualDeviceInsertData", &fn_scePadVirtualDeviceInsertData);
    }
    if (mbus_mod > 0) {
        getFunctionAddressByName(mbus_mod, "sceMbusBindDeviceWithUserId", &fn_sceMbusBindDeviceWithUserId);
    }
    if (hidc_mod > 0) {
        getFunctionAddressByName(hidc_mod, "sceHidControlDisconnectDevice", &fn_sceHidControlDisconnectDevice);
    }
    if (usr_mod > 0) {
        getFunctionAddressByName(usr_mod, "sceUserServiceGetInitialUser", &fn_sceUserServiceGetInitialUser);
    }
    if (usbd_mod > 0) {
        getFunctionAddressByName(usbd_mod, "sceUsbdDetachKernelDriver", &fn_sceUsbdDetachKernelDriver);
        getFunctionAddressByName(usbd_mod, "sceUsbdAttachKernelDriver", &fn_sceUsbdAttachKernelDriver);
        getFunctionAddressByName(usbd_mod, "sceUsbdClaimInterface", &fn_sceUsbdClaimInterface);
        getFunctionAddressByName(usbd_mod, "sceUsbdReleaseInterface", &fn_sceUsbdReleaseInterface);
    }

    if (!fn_scePadVirtualDeviceAddDevice || !fn_scePadVirtualDeviceInsertData) {
        return -1;
    }

    uint8_t vparam[64];
    memset(vparam, 0, sizeof(vparam));
    g_vpad_handle = fn_scePadVirtualDeviceAddDevice(0, vparam);
    if (g_vpad_handle < 0) return -1;

    int32_t user_id = 0x10000000;
    if (fn_sceUserServiceGetInitialUser) {
        fn_sceUserServiceGetInitialUser(&user_id);
    }
    if (fn_sceMbusBindDeviceWithUserId) {
        fn_sceMbusBindDeviceWithUserId(g_vpad_handle, user_id, 0);
    }
    return 0;
}

static void step_sensitivity_hotkey(int dir) {
    int prev = g_cfg.sens_level;
    int next = pc_clamp_sens_level(prev + dir);
    g_cfg.sens_level = next;
    g_cfg.sensitivity = pc_sensitivity_from_level(next);

    char toast[128];
    if (next == PC_SENS_LEVEL_MAX && dir > 0) {
        snprintf_s(toast, sizeof(toast), "PC Mouse Sens: MAX Level 10/10 (%.2fx)", g_cfg.sensitivity);
    } else if (next == PC_SENS_LEVEL_MIN && dir < 0) {
        snprintf_s(toast, sizeof(toast), "PC Mouse Sens: MIN Level 1/10 (%.2fx)", g_cfg.sensitivity);
    } else {
        snprintf_s(toast, sizeof(toast), "PC Mouse Sens: Level %d/10 (%.2fx)", next, g_cfg.sensitivity);
    }
    send_ps4_toast(toast);

    if (g_cfg.save_on_hotkey && next != prev) {
        save_independent_ini();
    }
}

static void cleanup_all(void) {
    g_running = 0;
    scePthreadMutexLock(&g_usb_lock);
    for (int i = 0; i < MAX_USB_DEVS; i++) {
        if (g_usb_devs[i].used && g_usb_devs[i].handle) {
            if (fn_sceUsbdReleaseInterface) {
                fn_sceUsbdReleaseInterface(g_usb_devs[i].handle, g_usb_devs[i].iface);
            }
            if (fn_sceUsbdAttachKernelDriver) {
                fn_sceUsbdAttachKernelDriver(g_usb_devs[i].handle, g_usb_devs[i].iface);
            }
            sceUsbdClose(g_usb_devs[i].handle);
            g_usb_devs[i].used = 0;
        }
    }
    scePthreadMutexUnlock(&g_usb_lock);

    if (g_vpad_handle >= 0 && fn_scePadVirtualDeviceDeleteDevice) {
        fn_scePadVirtualDeviceDeleteDevice(g_vpad_handle);
        g_vpad_handle = -1;
    }
    unlink(PC_RAW_STATUS);
}

int _main(struct thread* td) {
    (void)td;
    initKernel();
    initLibc();
    initPthread();
    initSysUtil();
    initUsb();
    initModule();

    init_defaults();
    stop_and_neutralize_kbm_ps4();
    load_independent_ini();
    save_independent_ini();

    sceUsbdInit();
    scePthreadMutexInit(&g_usb_lock, NULL, "kbm_pc_usb");

    if (init_virtual_ds4() < 0) {
        send_ps4_toast("kbm_pc_raw: Failed to start Virtual DS4");
        return 0;
    }

    g_running = 1;
    write_whole_file(PC_RAW_STATUS, "running\n", 8);

    ScePthread scan_thr;
    scePthreadCreate(&scan_thr, NULL, usb_rescan_thread, NULL, "kbm_pc_scan");

    char start_msg[128];
    snprintf_s(start_msg, sizeof(start_msg),
               "kbm_pc_raw.bin Ready | Level %d/10 (%.2fx) | Shift+PgUp/PgDn",
               g_cfg.sens_level, g_cfg.sensitivity);
    send_ps4_toast(start_msg);

    uint8_t kb_mods = 0;
    uint8_t kb_keys[6];
    memset(kb_keys, 0, sizeof(kb_keys));
    uint32_t mouse_btns = 0;

    while (g_running) {
        // Check optional stop command file
        if (file_present(PC_RAW_CMD)) {
            char cmd[64];
            if (read_whole_file(PC_RAW_CMD, cmd, sizeof(cmd)) > 0 && strncmp(cmd, "stop", 4) == 0) {
                unlink(PC_RAW_CMD);
                break;
            }
        }

        int32_t frame_dx = 0;
        int32_t frame_dy = 0;

        scePthreadMutexLock(&g_usb_lock);
        for (int i = 0; i < MAX_USB_DEVS; i++) {
            UsbHidDevice* dev = &g_usb_devs[i];
            if (!dev->used || !dev->handle) continue;

            uint8_t pkt[64];
            int xfer = 0;
            int rc = sceUsbdInterruptTransfer(dev->handle, dev->ep_in, pkt, dev->max_pkt, &xfer, 1);

            if (rc == LIBUSB_ERROR_NO_DEVICE || rc == LIBUSB_ERROR_IO) {
                sceUsbdClose(dev->handle);
                dev->used = 0;
                continue;
            }
            if (rc != 0 || xfer <= 0) continue;

            if (dev->is_mouse) {
                if (dev->has_report_id && pkt[0] != dev->report_id) continue;
                mouse_btns = extract_bits_unsigned(pkt, xfer, dev->btn_bit_off, dev->btn_bit_len);
                frame_dx += extract_bits_signed(pkt, xfer, dev->x_bit_off, dev->x_bit_len);
                frame_dy += extract_bits_signed(pkt, xfer, dev->y_bit_off, dev->y_bit_len);
            } else if (dev->is_keyboard && xfer >= 8) {
                kb_mods = pkt[0];
                memcpy(kb_keys, pkt + 2, 6);
            }
        }
        scePthreadMutexUnlock(&g_usb_lock);

        int shift_held = (kb_mods & (HID_MOD_LSHIFT | HID_MOD_RSHIFT)) != 0;
        int ctrl_held  = (kb_mods & (HID_MOD_LCTRL  | HID_MOD_RCTRL))  != 0;
        int alt_held   = (kb_mods & (HID_MOD_LALT   | HID_MOD_RALT))   != 0;

        int pgup_now = 0, pgdn_now = 0, end_now = 0;
        for (int k = 0; k < 6; k++) {
            if (kb_keys[k] == HID_KEY_PAGEUP)   pgup_now = 1;
            if (kb_keys[k] == HID_KEY_PAGEDOWN) pgdn_now = 1;
            if (kb_keys[k] == HID_KEY_END)      end_now  = 1;
        }

        // Ctrl + Alt + End -> clean exit
        if (ctrl_held && alt_held && end_now) {
            send_ps4_toast("kbm_pc_raw.bin Stopped");
            break;
        }

        // Shift + PageUp / PageDown -> adjust sensitivity strictly 1..10 degrees
        if (shift_held && pgup_now && !g_pgup_prev) {
            step_sensitivity_hotkey(+1);
        }
        if (shift_held && pgdn_now && !g_pgdn_prev) {
            step_sensitivity_hotkey(-1);
        }
        g_pgup_prev = pgup_now;
        g_pgdn_prev = pgdn_now;

        int is_ads = (mouse_btns & 0x02u) != 0;
        int is_fire = (mouse_btns & 0x01u) != 0;

        uint8_t rx = 128, ry = 128;
        uint64_t now_us = sceKernelGetProcessTime();
        pc_mouse_translate(frame_dx, frame_dy, is_ads, now_us, &g_cfg, &g_mouse_state, &rx, &ry);

        // Keyboard WASD + PS4 action buttons
        int move_x = 0, move_y = 0;
        uint32_t pad_btns = 0;
        if (shift_held && g_keys.l3 == 0xE1) pad_btns |= DS4_BTN_L3;

        for (int k = 0; k < 6; k++) {
            uint8_t kc = kb_keys[k];
            if (!kc) continue;
            if (kc == g_keys.up)         move_y -= 1;
            if (kc == g_keys.down)       move_y += 1;
            if (kc == g_keys.left)       move_x -= 1;
            if (kc == g_keys.right)      move_x += 1;
            if (kc == g_keys.cross)      pad_btns |= DS4_BTN_CROSS;
            if (kc == g_keys.circle)     pad_btns |= DS4_BTN_CIRCLE;
            if (kc == g_keys.square)     pad_btns |= DS4_BTN_SQUARE;
            if (kc == g_keys.triangle)   pad_btns |= DS4_BTN_TRIANGLE;
            if (kc == g_keys.l1)         pad_btns |= DS4_BTN_L1;
            if (kc == g_keys.r1)         pad_btns |= DS4_BTN_R1;
            if (kc == g_keys.r3)         pad_btns |= DS4_BTN_R3;
            if (kc == g_keys.options)    pad_btns |= DS4_BTN_OPTIONS;
            if (kc == g_keys.touchpad)   pad_btns |= DS4_BTN_TOUCHPAD;
            if (kc == g_keys.dpad_up)    pad_btns |= DS4_BTN_DPAD_UP;
            if (kc == g_keys.dpad_down)  pad_btns |= DS4_BTN_DPAD_DN;
            if (kc == g_keys.dpad_left)  pad_btns |= DS4_BTN_DPAD_LT;
            if (kc == g_keys.dpad_right) pad_btns |= DS4_BTN_DPAD_RT;
        }
        if (is_ads)  pad_btns |= DS4_BTN_L2;
        if (is_fire) pad_btns |= DS4_BTN_R2;

        VirtualPadInput vpad;
        memset(&vpad, 0, sizeof(vpad));
        vpad.buttons[0] = (uint8_t)(pad_btns & 0xFFu);
        vpad.buttons[1] = (uint8_t)((pad_btns >> 8) & 0xFFu);
        vpad.buttons[2] = (uint8_t)((pad_btns >> 16) & 0xFFu);
        vpad.lx = (move_x < 0) ? 0 : (move_x > 0 ? 255 : 128);
        vpad.ly = (move_y < 0) ? 0 : (move_y > 0 ? 255 : 128);
        vpad.rx = rx;
        vpad.ry = ry;
        vpad.l2 = is_ads ? 255 : 0;
        vpad.r2 = is_fire ? 255 : 0;

        fn_scePadVirtualDeviceInsertData(g_vpad_handle, &vpad, sizeof(vpad));
        sceKernelUsleep(POLL_US);
    }

    cleanup_all();
    sceUsbdExit();
    return 0;
}
