# sn30-fw

Patches for the 8BitDo SN30 Pro / SF30 Pro firmware **V2.07**. The patch is C code (`src/`). It is compiled with `arm-none-eabi-gcc` and added to the end of the official image. Nothing from the vendor image is stored in this repository. (pls don't dmca me)

## Why?

Only the Switch mode used to carry motion data, there was a half baked attempt at this for D-input in the fw which would halfway softlock the controller into a weird motion mode if used. So this patch adds:
- **Gyro in every mode.** DS4 and Switch reports carry motion data. In D-input mode the normal report (id 3, 31 bytes) has accelerometer, gyroscope and a timestamp after the buttons. Programs that do not know the tail ignore it. SDL (and so Steam) reads it.
- **Better BMI160 handling.** FIFO reads, init time-outs so it can't freeze the controller, and a small Kalman filter.
- **Pairing.** Hold the pair button to start pairing. One click while pairing switches the controller off. Hold a mode button while pairing to restart in that mode with pairing on. On USB, pair button + mode button changes the mode live.

## Build

You need `python3` and `arm-none-eabi-gcc`.

1. Put the official file at `fw_v207/Firmware_SF30&SN30_Pro_V2.07.dat`.
2. Run `python3 tools/patch.py`.

The output is `build/v207/Firmware_SF30&SN30_Pro_v207_motion.dat`. Only the exact official V2.07 file is accepted (the tool checks its hash).

## Flash

1. Put the controller in its bootloader: hold **L + R + Start** while you plug in the USB cable. `lsusb` must show `2dc8:5750`.
2. Find the device: `fwupdtool get-devices`.
3. Flash: `fwupdtool install-blob --allow-older --allow-reinstall "build/v207/Firmware_SF30&SN30_Pro_v207_motion.dat" DEVICE-ID`.

The controller restarts. A message like "unexpected device response" at the end is normal.

To go back, flash the official `.dat` the same way.

## What to expect

- Tested on hardware: the flash, and the D-input report with motion data.
- The bootloader is not changed, so a bad image can be replaced. Use this at your own risk. It's technically impossible to fully brick your controller granted that you don't somehow manage to overwrite the flash region for the BL.
- `tools/enter_bootloader.py` is meant to enter the bootloader by software. It is not reliable yet: in D-input and DS4 mode the controller vibrates instead.
