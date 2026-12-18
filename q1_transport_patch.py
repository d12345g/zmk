#!/usr/bin/env python3
"""Experimental Q1 Ultra ANSI transport patch for Keychron's rtl8762g fork.

Run from the repository root: python3 q1_transport_patch.py --apply
Without --apply, validates and prints the proposed diff only.

Does not download code, flash hardware, erase settings, or change the toolchain.
All source anchors are checked BEFORE any source files are changed.
Requires the original six SEL_* entries in the uploaded user's Fn keymap.
This is a proposed implementation, NOT hardware-validated firmware.
SPDX-License-Identifier: MIT
"""
from __future__ import annotations
import argparse
import difflib
import re
import sys
from pathlib import Path

HELPER = r'''/*
 * Experimental Q1 Ultra ANSI software transport selection.
 * SPDX-License-Identifier: MIT
 *
 * Included in behavior_keychron.c after its transport state variables.
 * Only active on CONFIG_SHIELD_KEYCHRON_Q1_ULTRA_ANSI.
 *
 * Design constraints:
 * - Keep the physical selector on Cable and USB power connected.
 * - New commands are separate from hardware MOD_* events.
 * - Save a selection, then reboot ONCE after all typing keys are released.
 * - Apply the stored selection after startup; do not hot-swap radio stacks.
 * - Moving the physical selector cancels and clears the software preference.
 *
 * Source-reviewed and host-mock tested, not hardware validated.
 */
#ifndef Q1_SOFT_HOST_TEST
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/util.h>
#endif

BUILD_ASSERT(IS_ENABLED(CONFIG_SETTINGS), "Q1 software selection requires settings");
BUILD_ASSERT(IS_ENABLED(CONFIG_ZMK_LAUNCHER), "Q1 software selection requires Launcher support");
BUILD_ASSERT(IS_ENABLED(CONFIG_PM), "Q1 software selection requires key-count support");
BUILD_ASSERT(ZMK_TRANSPORT_USB == 0 && ZMK_TRANSPORT_BLE == 1 && ZMK_TRANSPORT_PPT == 2,
             "Unexpected transport numbering");

/* This helper is implemented by Keychron's launcher.c. */
int load_immediate_value(const char *name, void *dest, size_t len);
bool all_key_up(void);

static const struct gpio_dt_spec q1_ble_selector =
    GPIO_DT_SPEC_GET_BY_IDX(DT_NODELABEL(kscan1), input_gpios, 1);
static const struct gpio_dt_spec q1_ppt_selector =
    GPIO_DT_SPEC_GET_BY_IDX(DT_NODELABEL(kscan1), input_gpios, 2);

static uint8_t q1_saved_mode = ZMK_TRANSPORT_USB;
static bool q1_soft_ready;
static int q1_armed_mode = -1;
static int q1_requested_mode = -1;
static void q1_restore_worker(struct k_work *work);
static void q1_switch_worker(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(q1_restore_work, q1_restore_worker);
static K_WORK_DELAYABLE_DEFINE(q1_switch_work, q1_switch_worker);

static bool q1_cable_selector(void) {
    int ble = gpio_pin_get_dt(&q1_ble_selector);
    int ppt = gpio_pin_get_dt(&q1_ppt_selector);
    /* Treat read errors and ambiguous switch positions as NOT Cable. */
    return ble == 0 && ppt == 0;
}

static bool q1_usb_power_present(void) {
    return gpio_pin_get_dt(&usb_det) > 0;
}

static int q1_store_mode(uint8_t mode) {
    if (q1_saved_mode == mode) {
        return 0;
    }
    int err = settings_save_one("q1soft/mode", &mode, sizeof(mode));
    if (err == 0) {
        q1_saved_mode = mode;
    } else {
        LOG_ERR("Q1 software mode save failed: %d", err);
    }
    return err;
}

static void q1_cancel_pending(void) {
    q1_armed_mode = -1;
    q1_requested_mode = -1;
    k_work_cancel_delayable(&q1_restore_work);
    k_work_cancel_delayable(&q1_switch_work);
}

static void q1_physical_selector_event(void) {
    /* Keep the original physical-switch handlers, including their resets. */
    q1_cancel_pending();
    if (q1_soft_ready) {
        (void)q1_store_mode(ZMK_TRANSPORT_USB);
    }
}

static void q1_restore_worker(struct k_work *work) {
    ARG_UNUSED(work);
    if (!q1_soft_ready || !q1_cable_selector() || !q1_usb_power_present()) {
        return;
    }
    if (q1_saved_mode == ZMK_TRANSPORT_USB) {
        return; /* Let the normal USB-detection handler do its job. */
    }
    if (q1_armed_mode >= 0 || q1_requested_mode >= 0) {
        return;
    }
    if (!all_key_up()) {
        k_work_reschedule(&q1_restore_work, K_MSEC(20));
        return;
    }

    /* At this point only the USB endpoint has been selected since reset. */
    if (last_trans != ZMK_TRANSPORT_USB) {
        LOG_ERR("Q1 restore refused: a radio was already selected");
        return;
    }
    hardware_select_transport = (enum zmk_transport)q1_saved_mode;
    last_trans = q1_saved_mode;
#if CONFIG_ENABLE_GPIO_LED
    gpio_led_power_on();
    aon_clear_state(AON_STATE_SLEEP);
#endif
    if (q1_saved_mode == ZMK_TRANSPORT_PPT) {
        set_ppt_report_rate();
    }
    LOG_WRN("Q1 restoring software transport %u", q1_saved_mode);
    (void)zmk_endpoints_select_transport(hardware_select_transport);
}

static void q1_switch_worker(struct k_work *work) {
    ARG_UNUSED(work);
    int target = q1_requested_mode;
    if (target < ZMK_TRANSPORT_USB || target > ZMK_TRANSPORT_PPT) {
        return;
    }
    if (!q1_soft_ready || !q1_cable_selector() || !q1_usb_power_present()) {
        q1_requested_mode = -1;
        return;
    }
    /* This includes Fn: do not reboot with a shortcut still held. */
    if (!all_key_up()) {
        k_work_reschedule(&q1_switch_work, K_MSEC(20));
        return;
    }
    q1_requested_mode = -1;
    if (q1_saved_mode == target &&
        zmk_endpoints_selected().transport == (enum zmk_transport)target) {
        return;
    }
    if (q1_store_mode((uint8_t)target) != 0) {
        return; /* Never reset unless the new preference was saved. */
    }

    zmk_hid_keyboard_clear();
    zmk_hid_consumer_clear();
    (void)zmk_endpoints_send_report(HID_USAGE_KEY);
    (void)zmk_endpoints_send_report(HID_USAGE_CONSUMER);
#if CONFIG_LED_STRIP
    zmk_rgb_matrix_off();
#endif
    k_msleep(50);
    LOG_WRN("Q1 rebooting into software transport %d", target);
    LOG_PANIC();
    app_system_reset(WDT_FLAG_RESET_SOC);
}

/* Called from main BEFORE enabling key-scan callbacks. */
void q1_soft_transport_boot(void) {
    int err = settings_subsys_init();
    if (err != 0) {
        LOG_ERR("Q1 settings initialization failed: %d", err);
        return;
    }
    uint8_t mode = ZMK_TRANSPORT_USB;
    err = load_immediate_value("q1soft/mode", &mode, sizeof(mode));
    if (err != 0 && err != -ENOENT) {
        LOG_ERR("Q1 stored mode read failed: %d", err);
        return;
    }
    q1_saved_mode = (err == 0 && mode <= ZMK_TRANSPORT_PPT) ? mode : ZMK_TRANSPORT_USB;
    q1_soft_ready = true;
    if (!q1_cable_selector()) {
        (void)q1_store_mode(ZMK_TRANSPORT_USB);
        return;
    }
    /* Let normal startup / USB-detect events complete first. */
    k_work_reschedule(&q1_restore_work, K_MSEC(300));
}

/* -ENOTSUP means: continue into Keychron's original hardware handler. */
static int q1_soft_pressed(struct zmk_behavior_binding *binding) {
    if (binding->param1 == MOD_BLE || binding->param1 == MOD_PPT) {
        q1_physical_selector_event();
        return -ENOTSUP;
    }
    if (binding->param1 != Q1_SOFT_SELECT) {
        return -ENOTSUP;
    }
    if (binding->param2 > ZMK_TRANSPORT_PPT) {
        return -EINVAL;
    }
    if (!q1_soft_ready || !q1_cable_selector() || !q1_usb_power_present()) {
        LOG_WRN("Q1 software selection needs Cable position and USB power");
        return 0;
    }
    if (q1_armed_mode >= 0 || q1_requested_mode >= 0) {
        return 0;
    }
    k_work_cancel_delayable(&q1_restore_work);
    q1_armed_mode = (int)binding->param2;
    return 0;
}

static int q1_soft_released(struct zmk_behavior_binding *binding) {
    if (binding->param1 == MOD_BLE || binding->param1 == MOD_PPT) {
        q1_physical_selector_event();
        return -ENOTSUP;
    }
    if (binding->param1 != Q1_SOFT_SELECT) {
        return -ENOTSUP;
    }
    if (binding->param2 <= ZMK_TRANSPORT_PPT &&
        q1_armed_mode == (int)binding->param2) {
        q1_requested_mode = q1_armed_mode;
        q1_armed_mode = -1;
        k_work_reschedule(&q1_switch_work, K_MSEC(20));
    }
    return 0; /* Never run the MOD_USB / MOD_BLE / MOD_PPT release handlers. */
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
            if found != old:
                raise PatchError(f"{name} position {pos}: expected {old}, got {found}")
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
    return original, changed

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
            (args.root / 'q1-transport-patch.diff').write_text(patch, encoding='utf-8')
            print('Q1 software transport patch applied: 5 existing files changed, 1 helper added.')
            print('Experimental: selector Cable + USB power; switch after releasing ALL keys.')
        else:
            print('Validation passed. Dry run only; use --apply to modify source files.')
        return 0
    except (OSError, PatchError) as exc:
        print(f'Q1 PATCH STOPPED: {exc}', file=sys.stderr)
        return 2

if __name__ == '__main__':
    raise SystemExit(main())
