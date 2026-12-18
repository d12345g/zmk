#!/usr/bin/env python3
"""Experimental Q1 Ultra ANSI transport patch V3 for Keychron's rtl8762g fork.

Run from the repository root: python3 q1_transport_patch_v3.py --apply
Without --apply, validates and prints the proposed diff only.

Does not download code, flash hardware, erase settings, or change the toolchain.
All source anchors are checked BEFORE any source files are changed.
Accepts the six SEL_* entries or the original stock &trans Fn positions.
V3: last control wins in every selector position. USB/same-radio changes are live.
Cross-radio changes still restart. No long-press selector-lock mechanism.
This revision has NOT been hardware validated or fully compiled here.
SPDX-License-Identifier: MIT
"""
from __future__ import annotations
import argparse
import hashlib
import json
import difflib
import re
import sys
from pathlib import Path

HELPER = r'''/*
 * Experimental Q1 Ultra ANSI transport control, revision 3 (last control wins).
 * SPDX-License-Identifier: MIT
 *
 * Included inside behavior_keychron.c, after its transport-state variables.
 * All callbacks below run on the system work queue after boot initialization.
 * Selector GPIO events are settled before choosing a mode: release of a contact
 * is NOT itself a command to reboot. A stationary selector never vetoes a key.
 * A mode + selector snapshot is saved together before a cross-radio restart.
 * At boot a changed selector wins; an unchanged selector restores that mode.
 * USB <-> the resident radio uses endpoint routing. BLE <-> PPT still restarts.
 * No attempt is made to run the two radio stacks in the same boot.
 */
#ifndef Q1_SOFT_HOST_TEST
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/util.h>
#include <zmk/ble.h>
#endif

BUILD_ASSERT(IS_ENABLED(CONFIG_SETTINGS), "Q1 selection requires settings");
BUILD_ASSERT(IS_ENABLED(CONFIG_ZMK_LAUNCHER), "Q1 selection requires Launcher");
BUILD_ASSERT(IS_ENABLED(CONFIG_PM), "Q1 selection requires key-count support");
BUILD_ASSERT(ZMK_TRANSPORT_USB == 0 && ZMK_TRANSPORT_BLE == 1 && ZMK_TRANSPORT_PPT == 2,
             "Unexpected transport numbering");

int load_immediate_value(const char *name, void *dest, size_t len);
bool all_key_up(void);
extern bool settings_enabled_dlps;

static const struct gpio_dt_spec q1_ble_selector =
    GPIO_DT_SPEC_GET_BY_IDX(DT_NODELABEL(kscan1), input_gpios, 1);
static const struct gpio_dt_spec q1_ppt_selector =
    GPIO_DT_SPEC_GET_BY_IDX(DT_NODELABEL(kscan1), input_gpios, 2);

#define Q1_MODE_KEY "q1soft3/state"
#define Q1_RECORD_TAG 0xA3
#define Q1_UNKNOWN_SELECTOR 3
#define Q1_SETTLE_MS 100
#define Q1_STARTUP_MS 300

enum q1_request_source { Q1_BOOT, Q1_SHORTCUT, Q1_SELECTOR };
struct q1_request {
    int mode;
    enum q1_request_source source;
    uint64_t order;
};

static bool q1_soft_ready;
static uint8_t q1_saved_record[4];
static bool q1_have_saved_record;
static int q1_last_selector = -1;
static int q1_armed_mode = -1;
static uint64_t q1_arm_order;
static uint64_t q1_order;
static uint64_t q1_completed_order;
static uint64_t q1_selector_order;
static bool q1_selector_dirty;
static int64_t q1_settle_until;
static int64_t q1_startup_until;
static struct q1_request q1_pending = {.mode = -1};
static void q1_transport_worker(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(q1_transport_work, q1_transport_worker);

/* Link-retention and idle-power guards used by endpoints.c/main.c/ble.c. */
bool q1_transport_manager_active(void) { return q1_soft_ready; }
bool q1_transport_usb_selected(void) {
    return q1_soft_ready && usb_power_on &&
           zmk_endpoints_selected().transport == ZMK_TRANSPORT_USB;
}

static int q1_read_selector(void) {
    int ble = gpio_pin_get_dt(&q1_ble_selector);
    int ppt = gpio_pin_get_dt(&q1_ppt_selector);
    if (ble < 0 || ppt < 0) {
        return -EIO;
    }
    /* 0=Cable (neither contact), 1=BLE, 2=PPT, 3=invalid/both contacts. */
    return (ble > 0 ? 1 : 0) | (ppt > 0 ? 2 : 0);
}

static bool q1_usb_power_present(void) {
    return gpio_pin_get_dt(&usb_det) > 0;
}

static bool q1_record_valid(const uint8_t *r) {
    return r[0] == Q1_RECORD_TAG && r[1] <= ZMK_TRANSPORT_PPT &&
           r[2] <= Q1_UNKNOWN_SELECTOR && r[3] == (uint8_t)(r[0] ^ r[1] ^ r[2]);
}

static int q1_store_selection(uint8_t mode, uint8_t selector) {
    uint8_t r[4] = {Q1_RECORD_TAG, mode, selector,
                    (uint8_t)(Q1_RECORD_TAG ^ mode ^ selector)};
    if (q1_have_saved_record && memcmp(r, q1_saved_record, sizeof(r)) == 0) {
        return 0;
    }
    bool previous_dlps = settings_enabled_dlps;
    settings_enabled_dlps = false;
    int err = settings_save_one(Q1_MODE_KEY, r, sizeof(r));
    settings_enabled_dlps = previous_dlps;
    if (err == 0) {
        memcpy(q1_saved_record, r, sizeof(r));
        q1_have_saved_record = true;
    } else {
        LOG_ERR("Q1 v3 selection save failed: %d", err);
    }
    return err;
}

static bool q1_needs_radio_restart(uint8_t target) {
    return target != ZMK_TRANSPORT_USB && last_trans != ZMK_TRANSPORT_USB &&
           last_trans != target;
}

static void q1_restart(void) {
    zmk_hid_keyboard_clear();
    zmk_hid_consumer_clear();
    (void)zmk_endpoints_send_report(HID_USAGE_KEY);
    (void)zmk_endpoints_send_report(HID_USAGE_CONSUMER);
#if IS_ENABLED(CONFIG_ZMK_MOUSE)
    zmk_hid_mouse_clear();
    (void)zmk_endpoints_send_mouse_report();
#endif
#if CONFIG_LED_STRIP
    zmk_rgb_matrix_off();
#endif
    k_msleep(50);
    LOG_PANIC();
    app_system_reset(WDT_FLAG_RESET_SOC);
}

static void q1_apply_live(uint8_t target) {
    bool same = hardware_select_transport == (enum zmk_transport)target &&
                zmk_endpoints_selected().transport == (enum zmk_transport)target;
    hardware_select_transport = (enum zmk_transport)target;
    if (target != ZMK_TRANSPORT_USB) {
        last_trans = target; /* A USB hop must NOT forget the resident radio. */
    }
    k_work_cancel_delayable(&sleep_work);
    set_force_sleep(false);
#if CONFIG_ENABLE_GPIO_LED
    gpio_led_power_on();
    aon_clear_state(AON_STATE_SLEEP);
#endif
    if (target == ZMK_TRANSPORT_USB) {
        set_usb_report_rate();
        if (q1_usb_power_present()) {
            (void)zmk_usb_init(); /* Made idempotent by this patch. */
        }
    } else if (target == ZMK_TRANSPORT_PPT) {
        set_ppt_report_rate();
    }
    /* The old endpoint is cleared before reports are routed to the new one. */
    (void)zmk_endpoints_select_transport(hardware_select_transport);
    if (same && target == ZMK_TRANSPORT_BLE) {
        zmk_ble_reconn();
    } else if (same && target == ZMK_TRANSPORT_PPT) {
        zmk_ppt_reconn();
    }
    if (q1_usb_power_present()) {
        exit_lowpower();
    }
    LOG_WRN("Q1 v3 live output %u; resident radio %u", target, last_trans);
}

static void q1_note_selector_event(void) {
    q1_selector_dirty = true;
    q1_selector_order = ++q1_order;
    q1_settle_until = k_uptime_get() + Q1_SETTLE_MS;
    k_work_reschedule(&q1_transport_work, K_MSEC(Q1_SETTLE_MS));
}

static void q1_accept_selector_sample(int selector) {
    if (selector < 0 || selector == q1_last_selector) {
        return; /* Startup reports of a held contact are NOT new selections. */
    }
    q1_last_selector = selector;
    if (selector > ZMK_TRANSPORT_PPT) {
        LOG_WRN("Q1 v3 ambiguous selector: keeping current output; shortcuts still usable");
        return;
    }
    if (q1_selector_order >= q1_completed_order &&
        (q1_pending.mode < 0 || q1_selector_order >= q1_pending.order)) {
        q1_pending = (struct q1_request){selector, Q1_SELECTOR, q1_selector_order};
    }
    if (q1_armed_mode >= 0 && q1_selector_order > q1_arm_order) {
        q1_armed_mode = -1; /* A later physical movement cancels an older held shortcut. */
    }
}

static void q1_transport_worker(struct k_work *work) {
    ARG_UNUSED(work);
    if (!q1_soft_ready) {
        return;
    }
    int64_t now = k_uptime_get();
    if (now < q1_startup_until) {
        k_work_reschedule(&q1_transport_work, K_MSEC(q1_startup_until - now));
        return;
    }
    if (q1_selector_dirty) {
        if (now < q1_settle_until) {
            k_work_reschedule(&q1_transport_work, K_MSEC(q1_settle_until - now));
            return;
        }
        q1_selector_dirty = false;
        q1_accept_selector_sample(q1_read_selector());
    }
    if (q1_pending.mode < 0) {
        return;
    }
    /* Catch a moved selector even if its debounced callback is still queued. */
    int selector = q1_read_selector();
    if (selector >= 0 && selector != q1_last_selector) {
        q1_note_selector_event();
        return;
    }
    if (!all_key_up()) {
        k_work_reschedule(&q1_transport_work, K_MSEC(20));
        return;
    }
    struct q1_request request = q1_pending;
    q1_pending.mode = -1;
    if (request.order < q1_completed_order || request.mode > ZMK_TRANSPORT_PPT) {
        return;
    }
    if (request.source == Q1_SHORTCUT && request.mode == ZMK_TRANSPORT_USB &&
        !q1_usb_power_present()) {
        LOG_WRN("Q1 v3: USB shortcut needs a plugged-in USB cable");
        return;
    }
    uint8_t snapshot = selector >= 0 ? (uint8_t)selector : Q1_UNKNOWN_SELECTOR;
    bool restart = q1_needs_radio_restart((uint8_t)request.mode);
    if (request.source == Q1_BOOT && restart) {
        LOG_ERR("Q1 v3 unexpected radio during boot; refusing a reset loop");
        return;
    }
    if (q1_store_selection((uint8_t)request.mode, snapshot) != 0) {
        /* A physical target can still be applied live if storage failed.
         * Never reboot without a durable record of the requested next mode. */
        if (restart || request.source == Q1_SHORTCUT) {
            return;
        }
    }
    q1_completed_order = request.order;
    if (restart) {
        LOG_WRN("Q1 v3 changing radio family: one restart into %d", request.mode);
        q1_restart();
        return;
    }
    q1_apply_live((uint8_t)request.mode);
}

/* Called before the key-scan callbacks are enabled; the GPIO devices already exist. */
void q1_soft_transport_boot(void) {
    int err = settings_subsys_init();
    if (err != 0) {
        LOG_ERR("Q1 v3 settings init failed: %d; retaining stock switch handlers", err);
        return;
    }
    uint8_t record[4] = {0};
    err = load_immediate_value(Q1_MODE_KEY, record, sizeof(record));
    q1_have_saved_record = err == 0 && q1_record_valid(record);
    if (q1_have_saved_record) {
        memcpy(q1_saved_record, record, sizeof(record));
    } else if (err != 0 && err != -ENOENT) {
        LOG_ERR("Q1 v3 stored selection unavailable: %d", err);
    }
    q1_last_selector = q1_read_selector();
    int target = q1_last_selector >= 0 && q1_last_selector <= ZMK_TRANSPORT_PPT
                     ? q1_last_selector : ZMK_TRANSPORT_USB;
    /* A switch moved while powered off overrides the saved shortcut too.
     * A stuck/unchanged switch does not undo a saved choice at each reboot. */
    if (q1_have_saved_record &&
        (q1_last_selector < 0 || record[2] == (uint8_t)q1_last_selector)) {
        target = record[1];
    }
    q1_pending = (struct q1_request){target, Q1_BOOT, 0};
    q1_startup_until = k_uptime_get() + Q1_STARTUP_MS;
    q1_soft_ready = true;
    k_work_reschedule(&q1_transport_work, K_MSEC(Q1_STARTUP_MS));
}

/* -ENOTSUP means continue into Keychron's ORIGINAL handler. */
static int q1_soft_pressed(struct zmk_behavior_binding *binding) {
    if (binding->param1 == MOD_BLE || binding->param1 == MOD_PPT) {
        if (!q1_soft_ready) {
            return -ENOTSUP;
        }
        q1_note_selector_event();
        return 0;
    }
    if (binding->param1 == MOD_USB && q1_soft_ready) {
        /* Cable insertion is power detection, NOT a selector movement. */
        usb_power_on = 1;
        clear_bat_shutdown();
        (void)zmk_usb_init();
        exit_lowpower();
        if (hardware_select_transport == ZMK_TRANSPORT_USB) {
            k_work_cancel_delayable(&sleep_work);
            set_force_sleep(false);
        }
        return 0;
    }
    if (binding->param1 != Q1_SOFT_SELECT) {
        return -ENOTSUP;
    }
    if (binding->param2 > ZMK_TRANSPORT_PPT) {
        return -EINVAL;
    }
    if (!q1_soft_ready) {
        return 0;
    }
    /* Observe a preceding movement before recording the order of this key. */
    int selector = q1_read_selector();
    if (!q1_selector_dirty && selector >= 0 && selector != q1_last_selector) {
        q1_note_selector_event();
    }
    q1_armed_mode = (int)binding->param2;
    q1_arm_order = ++q1_order;
    return 0;
}

static int q1_soft_released(struct zmk_behavior_binding *binding) {
    if (binding->param1 == MOD_BLE || binding->param1 == MOD_PPT) {
        if (!q1_soft_ready) {
            return -ENOTSUP;
        }
        q1_note_selector_event();
        return 0; /* Do not run the stock contact-release reset. */
    }
    if (binding->param1 != Q1_SOFT_SELECT) {
        /* Real USB removal still uses the stock power/deinitialization handler. */
        return -ENOTSUP;
    }
    if (binding->param2 <= ZMK_TRANSPORT_PPT &&
        q1_armed_mode == (int)binding->param2) {
        if (q1_arm_order >= q1_completed_order &&
            (q1_pending.mode < 0 || q1_arm_order >= q1_pending.order)) {
            q1_pending = (struct q1_request){q1_armed_mode, Q1_SHORTCUT, q1_arm_order};
        }
        q1_armed_mode = -1;
        k_work_reschedule(&q1_transport_work, K_MSEC(20));
    }
    return 0;
}

'''

HEADER = """
/* Q1 software transport commands; separate from the physical MOD_* controls. */
#define Q1_SOFT_SELECT 0x100
#define Q1_SW_USB Q1_SOFT_SELECT 0
#define Q1_SW_BLE Q1_SOFT_SELECT 1
#define Q1_SW_PPT Q1_SOFT_SELECT 2
"""
GUARD = "CONFIG_SHIELD_KEYCHRON_Q1_ULTRA_ANSI"
SHIELD = "app/boards/shields/keychron_q1_ultra_ansi/"

class PatchError(RuntimeError):
    pass

def once(text: str, old: str, new: str, description: str) -> str:
    count = text.count(old)
    if count != 1:
        raise PatchError(f"{description}: expected one exact anchor, found {count}. "
                         "No files were changed. Do not remove this check; review the source version.")
    return text.replace(old, new, 1)

def regex_once(text: str, pattern: str, replacement, description: str) -> str:
    matches = list(re.finditer(pattern, text, re.MULTILINE))
    if len(matches) != 1:
        raise PatchError(f"{description}: expected one function match, found {len(matches)}")
    return re.sub(pattern, replacement, text, count=1, flags=re.MULTILINE)

def strip_comments(text: str) -> str:
    # Preserve offsets so binding replacements do not disturb comments / layout.
    return re.sub(r"/\*.*?\*/|//[^\n]*", lambda m: ' ' * len(m[0]), text, flags=re.S)

def binding_spans(body: str):
    clean = strip_comments(body)
    refs = list(re.finditer(r"&[A-Za-z_]\w*", clean))
    result = []
    for i, match in enumerate(refs):
        end = refs[i + 1].start() if i + 1 < len(refs) else len(clean)
        chunk = clean[match.start():end]
        trimmed = chunk.rstrip()
        result.append((match.start(), match.start() + len(trimmed),
                       ' '.join(trimmed.split())))
    return result

def keymap_layer(text: str, name: str):
    pattern = r"\b" + re.escape(name) + r"\s*\{\s*bindings\s*=\s*<(?P<body>.*?)>;"
    matches = list(re.finditer(pattern, text, flags=re.S))
    if len(matches) != 1:
        raise PatchError(f"Cannot locate exactly one bindings block for {name}")
    return matches[0]

def patch_keymap(text: str) -> str:
    # Q1 ANSI positions, checked against normal-layer mappings before use.
    checks = {29: '&kp PG_UP', 44: '&kp PG_DN', 58: '&kp HOME'}
    for name in ('default_layer', 'layer_two'):
        block = keymap_layer(text, name)
        spans = binding_spans(block['body'])
        if len(spans) != 87:
            raise PatchError(f"{name}: expected 87 bindings, found {len(spans)}")
        for pos, expected in checks.items():
            if spans[pos][2] != expected:
                raise PatchError(f"{name} position {pos}: expected {expected}, got {spans[pos][2]}")
        expected_controls = [('&mo 2' if name == 'default_layer' else '&none'),
                             '&kc SEL_BLE', '&kc SEL_PPT', '&kc SEL_USB', '&kc BATCHG']
        if [x[2] for x in spans[82:]] != expected_controls:
            raise PatchError(f"{name}: hardware control row differs from the reviewed layout")

    edits = []
    for name in ('layer_one', 'layer_three'):
        block = keymap_layer(text, name)
        spans = binding_spans(block['body'])
        if len(spans) != 87:
            raise PatchError(f"{name}: expected 87 bindings, found {len(spans)}")
        for pos, old, new in [(29, '&kc SEL_BLE', '&kc Q1_SW_BLE'),
                              (44, '&kc SEL_USB', '&kc Q1_SW_USB'),
                              (58, '&kc SEL_PPT', '&kc Q1_SW_PPT')]:
            start, end, found = spans[pos]
            if found not in (old, '&trans'):
                raise PatchError(f"{name} position {pos}: expected {old} or &trans, got {found}")
            offset = block.start('body')
            edits.append((offset + start, offset + end, new))
    for start, end, new in sorted(edits, reverse=True):
        text = text[:start] + new + text[end:]
    return text

def prepare(root: Path) -> tuple[dict[str, str], dict[str, str]]:
    names = [
        'app/include/dt-bindings/zmk/keychron.h',
        'app/src/behaviors/behavior_keychron.c',
        'app/src/main.c',
        'app/src/keymap.c',
        SHIELD + 'keychron_q1_ultra_ansi.keymap',
    ]
    original = {}
    for name in names:
        path = root / name
        if not path.is_file():
            raise PatchError(f"Missing {name}. Run at the root of your rtl8762g fork.")
        original[name] = path.read_text(encoding='utf-8')
    if any('Q1_SOFT_SELECT' in text or 'q1_soft_transport' in text for text in original.values()):
        raise PatchError('Patch markers already exist. Use a fresh checkout; do not apply twice.')
    helper_path = 'app/src/behaviors/q1_soft_transport.inc'
    if (root / helper_path).exists():
        raise PatchError(f'{helper_path} already exists; refusing to overwrite it.')
    kconfig = (root / (SHIELD + 'Kconfig.shield')).read_text(encoding='utf-8')
    if 'config SHIELD_KEYCHRON_Q1_ULTRA_ANSI' not in kconfig:
        raise PatchError('Expected Q1 ANSI shield configuration not found.')
    endpoints = (root / 'app/src/endpoints.c').read_text(encoding='utf-8')
    if ('#define USE_HARDWARE_SELECT_TRANSPORT' not in endpoints or
        'return get_hardware_select_transport();' not in endpoints):
        raise PatchError('Endpoint selection differs from the reviewed Keychron implementation.')
    launcher = (root / 'app/src/launcher/launcher.c').read_text(encoding='utf-8')
    if 'int load_immediate_value(' not in launcher:
        raise PatchError('Required Keychron settings loader not found.')
    kscan = (root / 'app/src/kscan.c').read_text(encoding='utf-8')
    if 'bool all_key_up(void)' not in kscan:
        raise PatchError('Required key-release detection helper not found.')
    overlay = (root / (SHIELD + 'keychron_q1_ultra_ansi.overlay')).read_text(encoding='utf-8')
    direct = re.search(r'kscan1\s*:\s*\w+\s*\{.*?input-gpios\s*(.*?)\s*;', overlay, re.S)
    if not direct:
        raise PatchError('Cannot verify the direct-GPIO selector layout.')
    pins = re.findall(r'<\s*&gpioa\s+(\d+)\s+\(\s*GPIO_ACTIVE_LOW\s*\)\s*>',
                      strip_comments(direct[1]))
    if pins != ['31', '9', '8', '24', '18']:
        raise PatchError(f'Unexpected direct-GPIO order: {pins}. This patch is Q1 ANSI-specific.')

    changed = dict(original)
    header_name = names[0]
    if re.search(r'^\s*#define\s+\w+\s+(?:256|0x100)\b', changed[header_name], re.M):
        raise PatchError('Command ID 0x100 is already allocated; stop and review.')
    changed[header_name] = changed[header_name].rstrip() + '\n' + HEADER

    behavior_name = names[1]
    text = changed[behavior_name]
    anchor = 'uint8_t zmk_usb_power_on(void) { return usb_power_on; }'
    include = '\n#if ' + GUARD + '\n#include "q1_soft_transport.inc"\n#endif\n'
    text = once(text, anchor, anchor + include, 'behavior include insertion')
    for suffix, helper in [('pressed', 'q1_soft_pressed'), ('released', 'q1_soft_released')]:
        pattern = (r'(static int on_keymap_binding_' + suffix +
                   r'\(struct zmk_behavior_binding \*binding,\s*'
                   r'struct zmk_behavior_binding_event event\)\s*\{)')
        hook = ('\n#if ' + GUARD + '\n'
                '    int q1_result = ' + helper + '(binding);\n'
                '    if (q1_result != -ENOTSUP) {\n'
                '        return q1_result;\n'
                '    }\n#endif\n')
        text = regex_once(text, pattern, lambda m, hook=hook: m[1] + hook,
                          'behavior ' + suffix + ' hook')
    changed[behavior_name] = text

    main_name = names[2]
    text = changed[main_name]
    text = once(text, 'int main(void) {',
                '#if ' + GUARD + '\nvoid q1_soft_transport_boot(void);\n#endif\n'
                'int main(void) {', 'main prototype insertion')
    anchor = '        if (zmk_kscan_init(DEVICE_DT_GET(ZMK_MATRIX_NODE_ID)) != 0) {'
    text = once(text, anchor, '#if ' + GUARD + '\n'
                '        q1_soft_transport_boot();\n#endif\n' + anchor,
                'startup hook before key-scan callbacks')
    changed[main_name] = text

    keymap_c = names[3]
    text = changed[keymap_c]
    if '#include <dt-bindings/zmk/keychron.h>' not in text:
        text = once(text, '#include <zmk/keymap.h>',
                    '#include <zmk/keymap.h>\n#include <dt-bindings/zmk/keychron.h>',
                    'keymap command definitions')
    anchor = 'void update_zmk_keymap(uint8_t layer, uint8_t pos, struct zmk_behavior_binding *binding) {'
    pinning = """
#if CONFIG_SHIELD_KEYCHRON_Q1_ULTRA_ANSI
    /* Reserve just these six Fn slots, even when saved Launcher maps are loaded.
     * Other keys and the normal PgUp/PgDn/Home layer remain remappable.
     */
    if ((layer == 1 || layer == 3) && (pos == 29 || pos == 44 || pos == 58)) {
        zmk_keymap[layer][pos].behavior_dev = "keychron";
        zmk_keymap[layer][pos].param1 = Q1_SOFT_SELECT;
        zmk_keymap[layer][pos].param2 = (pos == 29) ? 1 : ((pos == 44) ? 0 : 2);
        return;
    }
#endif
"""
    changed[keymap_c] = once(text, anchor, anchor + pinning, 'reserve six Fn slots')
    changed[names[4]] = patch_keymap(changed[names[4]])
    original[helper_path] = ''
    changed[helper_path] = HELPER
    extend_v3(root, original, changed)
    return original, changed

def extend_v3(root: Path, original: dict[str, str], changed: dict[str, str]) -> None:
    endpoints_name = 'app/src/endpoints.c'
    text = (root / endpoints_name).read_text(encoding='utf-8')
    original[endpoints_name] = text
    for snippet in ('static uint8_t last_trans;',
                    'last_trans = ZMK_TRANSPORT_BLE;',
                    'last_trans = ZMK_TRANSPORT_PPT;'):
        if snippet not in original['app/src/behaviors/behavior_keychron.c']:
            raise PatchError('Hardware radio-history tracking differs from reviewed source.')
    text = once(text, 'static void update_current_endpoint(void);',
                'static void update_current_endpoint(void);\n#if ' + GUARD +
                '\nbool q1_transport_manager_active(void);\n#endif\n', 'manager declaration')
    old = '    if (preferred_transport == transport) {\n        return 0;\n    }'
    new = '    if (preferred_transport == transport) {\n#if ' + GUARD + '\n        update_current_endpoint();\n#endif\n        return 0;\n    }'
    text = once(text, old, new, 'refresh hardware-selected endpoint on same preference')
    text = once(text, '    disc_transport();', """#if CONFIG_SHIELD_KEYCHRON_Q1_ULTRA_ANSI
    /* USB output does not require destroying the idle radio association. */
    if (!(q1_transport_manager_active() &&
          get_hardware_select_transport() == ZMK_TRANSPORT_USB)) {
        disc_transport();
    }
#else
    disc_transport();
#endif""", 'retain idle radio link on USB selection')
    # Also release mouse buttons to the previous host, not just keyboard keys.
    anchor = '    zmk_endpoints_send_report(HID_USAGE_CONSUMER);'
    text = once(text, anchor, anchor + '\n#if ' + GUARD + ' && IS_ENABLED(CONFIG_ZMK_MOUSE)\n    zmk_endpoints_send_mouse_report();\n#endif', 'old endpoint mouse release')
    changed[endpoints_name] = text

    main_name = 'app/src/main.c'
    text = changed[main_name]
    text = once(text, 'void q1_soft_transport_boot(void);',
                'void q1_soft_transport_boot(void);\nbool q1_transport_usb_selected(void);\nvoid exit_lowpower(void);',
                'USB power guard declaration')
    text = once(text, 'void enter_lowpower(void) {', """void enter_lowpower(void) {
#if CONFIG_SHIELD_KEYCHRON_Q1_ULTRA_ANSI
    if (q1_transport_usb_selected()) {
        exit_lowpower();
        return;
    }
#endif""", 'idle radio must not lower CPU while USB is in use')
    changed[main_name] = text

    # A background wireless timeout can request sleep even while typing on USB.
    ble_name = 'app/src/ble.c'
    text = (root / ble_name).read_text(encoding='utf-8')
    original[ble_name] = text
    text = once(text, 'void sleep_worker(struct k_work *work) {', """#if CONFIG_SHIELD_KEYCHRON_Q1_ULTRA_ANSI
bool q1_transport_usb_selected(void);
#endif
void sleep_worker(struct k_work *work) {
#if CONFIG_SHIELD_KEYCHRON_Q1_ULTRA_ANSI
    if (q1_transport_usb_selected()) {
        return;
    }
#endif""", 'do not sleep USB because the idle wireless link timed out')
    changed[ble_name] = text

    # Track controller enable state, not HID readiness (enumeration is async).
    # Repeated init calls must not tear down or restart a live USB interface.
    usb_name = 'app/src/usb.c'
    text = (root / usb_name).read_text(encoding='utf-8')
    original[usb_name] = text
    text = once(text, 'uint8_t usb_configured = 0;',
                'uint8_t usb_configured = 0;\n#if ' + GUARD + '\nstatic bool q1_usb_enabled;\n#endif', 'USB enable tracker')
    text = once(text, 'int zmk_usb_init(void) {', """int zmk_usb_init(void) {
#if CONFIG_SHIELD_KEYCHRON_Q1_ULTRA_ANSI
    if (q1_usb_enabled) {
        return 0;
    }
#endif""", 'idempotent USB enable')
    text = once(text, '    usb_enable_ret = usb_enable(usb_status_cb);', """    usb_enable_ret = usb_enable(usb_status_cb);
#if CONFIG_SHIELD_KEYCHRON_Q1_ULTRA_ANSI
    if (usb_enable_ret == 0 || usb_enable_ret == -EALREADY) {
        q1_usb_enabled = true;
        usb_enable_ret = 0;
    }
#endif""", 'record USB enable success')
    text = once(text, '        usb_disable_ret = usb_disable();', """        usb_disable_ret = usb_disable();
#if CONFIG_SHIELD_KEYCHRON_Q1_ULTRA_ANSI
        if (usb_disable_ret == 0 || usb_disable_ret == -EALREADY) {
            q1_usb_enabled = false;
            usb_disable_ret = 0;
        }
#endif""", 'record cable-absent USB shutdown')
    text = once(text, '    usb_enable_ret = usb_disable();', """    usb_enable_ret = usb_disable();
#if CONFIG_SHIELD_KEYCHRON_Q1_ULTRA_ANSI
    if (usb_enable_ret == 0 || usb_enable_ret == -EALREADY) {
        q1_usb_enabled = false;
        usb_enable_ret = 0;
    }
#endif""", 'record real USB detach')
    # errno and bool are explicit instead of relying on transitive includes.
    text = once(text, '#include <zephyr/device.h>',
                '#include <errno.h>\n#include <stdbool.h>\n#include <zephyr/device.h>', 'USB C declarations')
    changed[usb_name] = text

def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path('.'))
    parser.add_argument('--apply', action='store_true', help='Write validated source changes')
    args = parser.parse_args()
    try:
        original, changed = prepare(args.root)
        patch = ''.join(''.join(difflib.unified_diff(original[name].splitlines(True),
                                                    text.splitlines(True),
                                                    fromfile='a/' + name,
                                                    tofile='b/' + name))
                        for name, text in changed.items())
        print(patch)
        if args.apply:
            for name, text in changed.items():
                (args.root / name).write_text(text, encoding='utf-8')
            (args.root / 'q1-transport-v3-patch.diff').write_text(patch, encoding='utf-8')
            info = {'patch_revision': 3, 'patch_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                    'source_before_sha256': {n: hashlib.sha256(t.encode()).hexdigest() for n, t in original.items()},
                    'source_after_sha256': {n: hashlib.sha256(t.encode()).hexdigest() for n, t in changed.items()},
                    'validation': 'Source anchors validated; not a hardware test.'}
            (args.root / 'q1-transport-v3-build-info.json').write_text(json.dumps(info, indent=2) + '\n', encoding='utf-8')
            print('Q1 transport V3 applied: 8 existing files changed, 1 helper added.')
            print('Experimental V3: last control wins; release ALL keys. BLE/PPT changes still reboot.')
        else:
            print('Validation passed. Dry run only; use --apply to modify source files.')
        return 0
    except (OSError, PatchError) as exc:
        print(f'Q1 PATCH STOPPED: {exc}', file=sys.stderr)
        return 2

if __name__ == '__main__':
    raise SystemExit(main())
