# Building the Keychron Q1 Ultra 8K Custom Firmware

## Purpose of This Fork

This fork modifies Keychron's ZMK firmware for the Q1 Ultra 8K ANSI to enable switching between Bluetooth, Wired USB and 2.4 GHz using keyboard shortcuts while retaining full functionality of the physical connection switch.

It provides an alternative method of switching connections if the physical selector becomes faulty or stuck in one position.

---

## Step 1 – Modify the Keymap

Ensure you are working on the `rtl8762g` branch.

Open the following file:

`app/boards/shields/keychron_q1_ultra_ansi/keychron_q1_ultra_ansi.keymap`

Locate the following two layers:

- `layer_one` – Mac Fn layer
- `layer_three` – Windows Fn layer

In both layers, replace the final `&trans` binding on the following rows:

| Row containing | Replacement | Shortcut |
|---|---|---|
| `&bt_pair_0 0 0` | `&kc SEL_BLE` | Fn + Page Up |
| `&rgb_ug RGB_EFF` | `&kc SEL_USB` | Fn + Page Down |
| `&rgb_ug RGB_EFR` | `&kc SEL_PPT` | Fn + Home |

Replace the existing bindings rather than adding new ones.

Leave `default_layer`, `layer_two` and both `//keychron control` sections unchanged.

Commit the changes.

**Note:** The V3 Python patch also supports the original stock keymap, so these manual edits are optional when using the patch.

---

## Step 2 – Add the Python Patch

Upload [q1_transport_patch_v3.py](./q1_transport_patch_v3.py) to the root of the repository.

This patch modifies the underlying firmware during compilation to allow connection switching through keyboard shortcuts while retaining the physical connection switch.

The keymap changes alone are not sufficient.

Only use the V3 patch. Do not apply previous versions alongside it.

---

## Step 3 – Create the GitHub Actions Workflow

1. Navigate to the root of the repository.
2. Click **Add file → Create new file**.
3. Enter the following filename:

`.github/workflows/q1-ultra.yml`

4. Paste the following YAML code into the file:

```yaml
name: Build Q1 Ultra 8K v3

on:
  workflow_dispatch:

permissions:
  contents: read

jobs:
  build:
    runs-on: ubuntu-latest

    container:
      image: docker.io/zmkfirmware/zmk-build-arm:3.5

    steps:
      - name: Checkout your firmware fork
        uses: actions/checkout@v4
        with:
          ref: rtl8762g

      - name: Initialize workspace
        run: west init -l app

      - name: Update modules
        run: west update

      - name: Export Zephyr CMake package
        run: west zephyr-export

      - name: Apply Q1 transport patch v3
        run: python3 q1_transport_patch_v3.py --apply

      - name
