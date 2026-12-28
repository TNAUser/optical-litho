# ASUS SDRW-08D2S-U A814 snapshot firmware

The application adds the read-only, 12-byte `F1/E0` snapshot used by `litho-core calibrate --sampler snapshot`. It returns a physical sector number, a raw angular counter, a raw spindle period and flags for unstable sector or timer reads. The firmware takes closely spaced sequential register reads and sends them in one USB response.

The patch and installer were qualified on an ASUS SDRW-08D2S-U with revision A814 and USB ID `0e8d:1887`. The installer currently requires the exact qualified stock dump and generated patch hashes. The USB identity alone is insufficient. Keep the original dump from your own drive.

## Back up and build

From this directory on Linux, put the drive in BOOT and save its original 1 MiB image. Use the actual SCSI device path if it differs from `/dev/sr0`.

```sh
sudo python3 install.py enter-boot /dev/sr0
sudo python3 install.py backup /dev/sr0 stock.bin
```

The installer creates the dump as owner-only. Make the local file readable by your account before building the patch. The CDD helper uses the pinned [odd-firmware-toolkit](https://github.com/TNAUser/odd-firmware-toolkit) codec.

```sh
sudo chown "$(id -u):$(id -g)" stock.bin
cargo run --locked --manifest-path cdd/Cargo.toml -- --decode stock.bin decoded.bin
python3 build_snapshot.py decoded.bin edited.bin
python3 test_snapshot.py edited.bin
cargo run --locked --manifest-path cdd/Cargo.toml -- \
  --fixed-snapshot-layout stock.bin edited.bin snapshot.bin
```

Stock SHA-256 `b2f091f4b43406b83632ae04abf808db0ad6c1252cfa74125dff5cbbdd0e418b`.

Snapshot SHA-256 `1b854d322cca58f0917233d479bade55547883001be01f6d1860e3f945024f83`.

## Install and verify

Keep the drive powered through verification. The measured installation rewrote the window from `0xB000` through `0x4AFFF`. The installer verifies the complete stock flash and the staged window, checks the mode input, sends one commit, waits for BOOT to become idle and compares the full readback to the patch. After commit, the BOOT reader can retain a stale high byte in its RAM transfer destination. The verifier clears that volatile byte when the descriptor confirms the stale value.

```sh
sudo python3 install.py install /dev/sr0 stock.bin snapshot.bin verified.bin --commit
```

If verification is inconclusive, leave USB connected. Use a new output filename with the separate verification command. Cold BOOT recovery after a failed application launch has not been established on this drive.

```sh
sudo python3 install.py verify /dev/sr0 stock.bin snapshot.bin retry-read.bin
```

After a matching readback, reconnect USB and check that the application returns as A814. Use the same blank DVD-R, anchor count and sampling window with `--sampler snapshot` and `--sampler legacy` to compare calibration results. The legacy sampler also works with stock A814 firmware.
