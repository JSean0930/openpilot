# raylib for the comma three

The UI is drawn in landscape on the CPU, then raylib has the display's rotator (`/dev/video2`) turn it to the panel.
The comma three's kernel can't attach the rotator's IOMMU (`SDEROT_ERR ... err:-28`), so no frame ever makes it to the screen.

`cpu-rotate.patch` makes raylib rotate on the CPU once the rotator fails. `launch_chffrplus.sh` puts the prebuilt module
next to the one from `comma-deps-raylib` (6.0.0.1.post115), and python prefers it.

To rebuild it, on a comma three with the version in `tici_requirements.txt` in mind:

```
git clone https://github.com/commaai/raylib && cd raylib && git checkout eed07930 && git apply cpu-rotate.patch
RAYLIB_BACKENDS=comma UV_CACHE_DIR=/data/uv_cache uv build --wheel
```

Then take `raylib_nb/_raylib_comma.cpython-312-aarch64-linux-gnu.so` out of the wheel and strip it (`strip --strip-unneeded`).
