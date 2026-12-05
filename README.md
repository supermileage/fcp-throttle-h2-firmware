# fcp-throttle-h2-firmware

## Flashing a classic Arduino Nano (ATmega328P)

The default PlatformIO environment targets a classic Nano with the new bootloader.
Connect the Nano with a USB data cable, then use PlatformIO's **Upload** command
in VS Code or run these commands in a PlatformIO terminal:

```sh
pio run -e nanoatmega328new
pio run -e nanoatmega328new -t upload
```

For a Nano with the old bootloader, use `-e nanoatmega328` instead.
If port detection fails, run `pio device list` and append `--upload-port COMx`
to the upload command, replacing `COMx` with the Nano's port.
The serial monitor baud rate is 9600.

These targets are for the classic ATmega328P Nano; Nano Every, Nano 33, and
Nano ESP32 boards need different targets. The existing `nucleo_l432kc`
environment remains available explicitly with `-e nucleo_l432kc`.

## Cloning the repo

This repository uses submodules, so to clone you must enter the command:

```
git clone --recurse-submodules <ENTER HTML OR SSH ADDRESS HERE>
```

If you have already cloned the repo, then you can navigate to your local copy of the repo and enter
```
git submodule init
git submodule update
```
