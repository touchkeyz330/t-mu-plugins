# TM3 Morph Workstation (MPC plugin, T-MU)

Source and touchscreen skin of the TM3 MPC instrument. The GitHub workflow
`.github/workflows/tm3-mpc.yml` builds it with Akai's MPC Plugin SDK and its official
zig toolchain and puts the two MPC libraries in `mpc/TM3/dist/`:

- `tm3-arm64.so` - MPC Live III, MPC XL
- `tm3-arm32.so` - MPC One, Live II, X, Key, Force

The sounds (Content/) are not in this repository: they are converted from a commercial
sample library for personal use.
