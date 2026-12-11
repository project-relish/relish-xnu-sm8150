# relish-xnu-sm8150

XNU for Qualcomm SM8150 (Snapdragon 855/855+) phones, part of [Project Relish](https://github.com/project-relish/relish).

- Commit 1 is Apple's xnu-12377.121.6 exactly as released (APSL-2.0). Everything after it is the port.
- One tree builds both kernels: iOS 27.2 and macOS 27 (`XNU_TARGET_OS_OSX`). Board config `SWEET`
  (`config/MASTER.arm64.sweet`, `.MacOSX`).
- Built by the scripts in the relish repo (`scripts/macos/mkmacos27kernel.sh` for macOS).
