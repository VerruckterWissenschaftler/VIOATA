# `piimage/` — OpenVINS Pi image baking recipe

This folder is a stage drop-in for [pi-gen](https://github.com/RPI-Distro/pi-gen),
the Raspberry Pi OS image generator. Running `build.sh` here produces a bootable
Pi image with OpenVINS already installed and auto-loaded on boot.

## Layout

```
piimage/
├── README.md              this file
├── build.sh               wrapper that clones pi-gen and runs the build
├── config                 pi-gen env (image name, locale, etc.)
└── stage-openvins/        the algorithm-specific stage
    ├── 00-packages          apt packages installed into the image
    ├── 01-run-chroot.sh     installation logic run in the chroot
    ├── prerun.sh            pre-build setup
    ├── EXPORT_IMAGE         flag that triggers .img export
    └── files/
        ├── load_openvins.sh   loads the saved Docker tarball at first boot
        ├── openvins-load.service  systemd unit invoking load_openvins.sh
        └── *_arm64.tar.gz   pre-built OpenVINS Docker image (ARM64)
```

## How the build works

1. `build.sh` clones pi-gen into `./pi-gen/` (or pulls if already present).
2. It symlinks `stage-openvins/` into pi-gen's stage list.
3. Pi-gen builds stages 0–5 (base Raspberry Pi OS) followed by `stage-openvins`,
   which installs Docker, copies the saved `openvins_arm64.tar.gz` into the
   image, and registers a systemd unit that runs `docker load` on first boot.
4. Output: a `.img` file under `pi-gen/deploy/` ready to flash.

## Why this exists

The Pi-side Docker images are large (hundreds of MB ARM tarballs). Without this
recipe, every fresh Pi has to either pull from a registry or run the full
algorithm build (which takes several hours on a Pi). The piimage workflow bakes
the pre-built image into the OS so a flashed SD card boots straight into a
working Docker daemon with the algorithm container ready to go.

## Re-creating from scratch

If you don't have the `*_arm64.tar.gz` artifact locally, build it on an x86 host
first:

```bash
cd D:/VIOATA/images/openvins
docker buildx build --platform linux/arm64 -t openvins:pi5 .
docker save openvins:pi5 -o stage-openvins/files/openvins_arm64.tar.gz
```

Then run `./build.sh` from this directory.

## Why pi-gen itself isn't checked in

The pi-gen repository (~50 MB of upstream tooling plus several GB of generated
build artefacts during a full run) belongs upstream. `build.sh` clones it on
demand so this folder stays small and tracks only the algorithm-specific
recipe.
