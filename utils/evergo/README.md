# evergo (MT6833P / Redmi Note 11T 5G) camera configuration

Runtime files that the MT6833P Xiaomi *evergo* board needs on top of a plain
`meson install`.  Everything here is board specific; nothing in `src/` depends
on it.

## What is installed where

| File | Destination | Purpose |
|---|---|---|
| `etc/libcamera/configuration.yaml` | `/etc/libcamera/configuration.yaml` | forces software ISP on for the `mtk-seninf` driver |
| `etc/udev/rules.d/70-dma-heap-video.rules` | `/etc/udev/rules.d/` | gives the logged in user access to `/dev/dma_heap/system` |
| `src/ipa/softisp/data/s5kjn1.yaml` | `$prefix/share/libcamera/ipa/softisp/` | tuning data, installed by `meson install` |

## Usage

```sh
meson setup build -Dpipelines=simple
ninja -C build
sudo ninja -C build install
sudo ./utils/evergo/install.sh
```

`install.sh --uninstall` removes both system wide files again.

## Why these are needed

* **Software ISP.**  The simple pipeline handler ships with software ISP
  disabled for `mtk-seninf` because the MediaTek boards it was validated on
  have an MDP converter (`mtk-mdp`) between the capture engine and memory.
  The evergo device tree has no such converter, so without the override
  application only ever receive the raw Bayer stream and nothing can display
  it.

* **dma-heap.**  The software ISP allocates its buffers with
  `libcamera::SharedMem`/dma-heap instead of ION.  Out of the box the heap is
  `root:root 0600`, so PipeWire - which runs as the desktop user - fails to
  allocate and the camera disappears from the device list.

## Known limitations

* GNOME Snapshot (aperture 50) never looks at `api.libcamera.rotation` and has
  no rotation support at all, while the S5KJN1 is mounted rotated by 90
  degrees.  Both the preview and the saved JPEG therefore come out sideways
  regardless of the `rotation` value exposed by the kernel driver.
* The processed stream is produced by the software ISP, i.e. on the CPU (or the
  GPU through `DebayerEGL`).  With the EGL path unavailable the pipeline falls
  back to the much slower CPU debayer.
