# ASUS SDRW-08D2S-U A814 snapshot firmware

The application adds the read-only, 12-byte `F1/E0` snapshot used by `litho-core calibrate --sampler snapshot`. It returns a physical sector number, a raw angular counter, a raw spindle period and flags for unstable sector or timer reads. The firmware takes closely spaced sequential register reads and sends them in one USB response.

The snapshot was tested on an ASUS SDRW-08D2S-U with revision A814 and USB ID `0e8d:1887`. The installer currently requires the exact qualified stock dump and generated patch hashes. The USB identity alone is insufficient. Keep the original dump from your own drive.

Each sector check reads 0x564B, 0x564C and 0x564D twice, in order. Finish both passes even on mismatch. The previous handler stopped after the middle byte on the second pass and could return a stale sector indefinitely. Reading the low byte separately restored progress. The exact hardware latch behavior is undocumented.

On one blank DVD-R the corrected command alone returned 67 consecutive +16 sector changes at LBA 0x004000 and 117 at 0x100000. This checks sector progress only. A window with no accepted samples cannot establish spindle speed or calibration accuracy. The hardware test upgraded an earlier snapshot build. The stock-to-current path below was checked offline.

## Back up and build

From this directory on Linux, put the drive in BOOT and save its original 1 MiB image. Use the actual SCSI device path if it differs from `/dev/sr0`.

```sh
sudo python3 install.py enter-boot /dev/sr0
sudo python3 install.py backup /dev/sr0 stock.bin
```

The installer creates the dump as owner-only. Make the local file readable by your account before building the patch. The CDD helper uses the MT1887 library pinned to [toolkit commit 2688a6d](https://github.com/Txoka/odd-firmware-toolkit/commit/2688a6d1de5ee346bce04ca019b2dba734c3a9af) from [toolkit PR #1](https://github.com/TNAUser/odd-firmware-toolkit/pull/1). The library regenerates every compressed block. Optical Litho selects the encoders for two groups of blocks to preserve their combined sizes. The fixed build checks that all other blocks stay in place and that exactly the seven qualified 4 KiB sectors change. The default toolkit CLI does not apply this policy.

```sh
sudo chown "$(id -u):$(id -g)" stock.bin
cargo run --locked --manifest-path cdd/Cargo.toml -- --decode stock.bin decoded.bin
python3 build_snapshot.py decoded.bin edited.bin
python3 test_snapshot.py edited.bin
cargo run --locked --manifest-path cdd/Cargo.toml -- \
  --fixed-snapshot-layout stock.bin edited.bin snapshot.bin
```

Stock SHA-256 `b2f091f4b43406b83632ae04abf808db0ad6c1252cfa74125dff5cbbdd0e418b`.

Snapshot SHA-256 `516c5b1d5cd5a802cc93853343d69ad4734026d939e8d5f69b31f46be1b34318`.

To test the build offline, run `python3 test_rebuild.py stock.bin` with the qualified stock file. This rebuilds in a temporary directory, runs the handler tests and checks both digests against the installer constants. It never opens the drive.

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
