# Building the Keychron Q1 Ultra 8K Custom Firmware

## Step 1 – Fork the original repository

1. Open [Keychron's ZMK repository](https://github.com/Keychron/zmk/tree/rtl8762g).
2. Click **Fork** and create a copy of the repository.
3. Untick **Copy the default branch only** when creating the fork.
4. Select `rtl8762g` as the working branch.
5. Set `rtl8762g` as the default branch under repository settings.

---

## Step 2 – Modify the keymap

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

## Step 3 – Add the Python patch

Upload `q1_transport_patch_v3.py` to the root of the repository.

This patch modifies the underlying firmware during compilation to allow connection switching through keyboard shortcuts while retaining the physical connection switch.

The keymap changes alone are not sufficient.

Only use the V3 patch. Do not apply previous versions alongside it.

---

## Step 4 – Create the GitHub Actions workflow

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

      - name: Build Q1 Ultra ANSI
        run: |
          cd app
          west build -d build -p -b keychron -- -DSHIELD=keychron_q1_ultra_ansi

      - name: Collect firmware and build record
        run: |
          test -s app/build/zephyr/zmk.bin
          mkdir -p firmware-v3
          cp app/build/zephyr/zmk.bin firmware-v3/zmk.bin
          cp q1-transport-v3-patch.diff firmware-v3/
          cp q1-transport-v3-build-info.json firmware-v3/
          git config --global --add safe.directory "$GITHUB_WORKSPACE"
          git rev-parse HEAD > firmware-v3/SOURCE_COMMIT.txt
          cd firmware-v3
          sha256sum zmk.bin > SHA256SUMS.txt

      - name: Upload firmware
        uses: actions/upload-artifact@v4
        with:
          name: Q1-Ultra-8K-ANSI-v3
          path: firmware-v3/
          if-no-files-found: error
          retention-days: 7
```

5. Commit the file to the `rtl8762g` branch.

---

## Step 5 – Disable unnecessary workflows

The original repository contains automatic workflows that may run whenever a commit is made.

1. Open the **Actions** tab.
2. Select **Build ZMK**.
3. Click the three-dot menu and select **Disable workflow**.
4. Repeat for **pre-commit**.

Keep **Build Q1 Ultra 8K v3** enabled.

---

## Step 6 – Compile the firmware

1. Open the **Actions** tab.
2. Select **Build Q1 Ultra 8K v3**.
3. Click **Run workflow**.
4. Select the `rtl8762g` branch.
5. Click the green **Run workflow** button.
6. Wait for compilation to complete.

The build log should confirm the following target:

```text
Board: keychron
Shield(s): keychron_q1_ultra_ansi
```

A green tick indicates that the build completed successfully.

---

## Step 7 – Download the compiled firmware

1. Open the successful workflow run.
2. Scroll down to **Artifacts**.
3. Download `Q1-Ultra-8K-ANSI-v3`.
4. Extract the downloaded ZIP file.

The extracted folder contains:

| File | Description |
|---|---|
| `zmk.bin` | Compiled firmware |
| `SHA256SUMS.txt` | Firmware checksum |
| `SOURCE_COMMIT.txt` | Source commit used for compilation |
| `q1-transport-v3-patch.diff` | Changes applied by the Python patch |
| `q1-transport-v3-build-info.json` | Build information |

Keep a permanent copy of these files, as the GitHub Actions artifact expires after seven days.

---

## Step 8 – Verify the firmware checksum

Open PowerShell in the extracted folder and run:

```powershell
Get-FileHash .\zmk.bin -Algorithm SHA256
```

Compare the resulting checksum with the value in `SHA256SUMS.txt`.

Both values should match.

---

## Step 9 – Install the firmware

The compiled `zmk.bin` is now ready for installation using the compatible Realtek HID Flasher.

Follow the [Installation Guide](./README.md#installation-guide) in the main README.
