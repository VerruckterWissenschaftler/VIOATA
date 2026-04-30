# `piimage/` — SVO Pro Pi image baking recipe

This folder is a stage drop-in for [pi-gen](https://github.com/RPI-Distro/pi-gen),
the Raspberry Pi OS image generator. Running `build.sh` here produces a
bootable Pi image with SVO Pro already installed and auto-loaded on boot.

## Layout

```
piimage/
├── README.md              this file
├── build.sh               wrapper that clones pi-gen and runs the build
├── config                 pi-gen env (image name, locale, etc.)
└── stage-svo/             the algorithm-specific stage
    ├── 00-packages          apt packages installed into the image
    ├── 01-run-chroot.sh     installation logic run in the chroot
    ├── prerun.sh            pre-build setup
    ├── EXPORT_IMAGE         flag that triggers .img export
    └── files/
        ├── load_svo.sh        loads the saved Docker tarball at first boot
        ├── svo-load.service   systemd unit invoking load_svo.sh
        └── svo_pro_arm64.tar.gz  pre-built SVO Pro Docker image (ARM64)
```

## How the build works

1. `build.sh` clones pi-gen into `./pi-gen/` (or pulls if already present).
2. It symlinks `stage-svo/` into pi-gen's stage list.
3. Pi-gen builds stages 0–5 (base Raspberry Pi OS) followed by `stage-svo`,
   which installs Docker, copies the saved `svo_pro_arm64.tar.gz` into the
   image, and registers a systemd unit that runs `docker load` on first boot.
4. Output: a `.img` file under `pi-gen/deploy/` ready to flash.

## Re-creating from scratch

If you don't have the `svo_pro_arm64.tar.gz` artifact locally, build it on an
x86 host first:

```bash
cd D:/VIOATA/images/svo_pro
docker buildx build --platform linux/arm64 -t svo_pro:pi5 .
docker save svo_pro:pi5 -o piimage/stage-svo/files/svo_pro_arm64.tar.gz
```

Then run `./build.sh` from this directory.

## Why pi-gen itself isn't checked in

The pi-gen repository (~50 MB upstream + several GB of generated build
artefacts during a full run) belongs upstream. `build.sh` clones it on demand
so this folder stays small and tracks only the algorithm-specific recipe.
