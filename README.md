# raptor-hal

Hardware Abstraction Layer for the Raptor Streaming System (RSS). Provides a
unified C API over the Ingenic IMP SDK, abstracting away the differences between
three SDK generations, over the Novatek HDAL, and over the HiSilicon MPP, so that
RSS daemons (RVD, RAD, RIC) can target 10 Ingenic SoCs, the Novatek NA51055 and
the HiSilicon Hi3516CV610 from a single codebase.

## Supported Platforms

| SoC | SDK Generation | Notes |
|-----|---------------|-------|
| T10 | Old | XBurst1, built with the T20 SDK |
| T20 | Old | XBurst1, H.264 only |
| T21 | Old | XBurst1 |
| T23 | Old | XBurst1, extended OSD |
| T30 | Old | XBurst1 |
| T31 | New | XBurst1, primary dev target |
| T32 | New (hybrid) | XBurst1, multi-sensor, old-style type names |
| T33 | New (hybrid) | XBurst1, T32-compatible, no DMIC/WDR |
| T40 | IMPVI | XBurst2, multi-sensor |
| T41 | IMPVI | XBurst2, multi-sensor |
| NA51055 | Novatek HDAL | ARM Cortex-A9 (NT98529), one backend in `src/hal_novatek.c` |
| HI3516CV6XX | HiSilicon MPP | ARM Cortex-A7 (Hi3516CV610), one backend in `src/hisilicon/hal_hisilicon.c`; H.264/H.265, JPEG, OSD, motion (software), audio; no IR-cut, ISP tuning or privacy mask yet |

SDK generation differences (encoder struct layout, RC mode enums, ISP function
signatures, ring buffer semantics) are handled internally via compile-time
`HAL_OLD_SDK` / `HAL_NEW_SDK` / `HAL_IMPVI_SDK` macros. NA51055 builds only the
Novatek backend, with no IMP sources.

## Build

Produces a static library `libraptor_hal.a`. Requires the
[ingenic-headers](https://github.com/thingino/ingenic-headers) repo.

```
make PLATFORM=T31 CROSS_COMPILE=mipsel-linux-
```

### Variables

| Variable | Required | Default | Description |
|----------|----------|---------|-------------|
| `PLATFORM` | yes | -- | Target SoC: T10, T20, T21, T23, T30, T31, T32, T33, T40, T41, NA51055, HI3516CV6XX |
| `CROSS_COMPILE` | yes | -- | Toolchain prefix (e.g. `mipsel-linux-`) |
| `INGENIC_HEADERS` | no | `../ingenic-headers` | Path to SDK header repo |
| `INGENIC_LIB` | no | `../ingenic-lib` | Path to SDK library repo |
| `HDAL_INCLUDE` | NA51055 | `hdal-include` | Path to the Novatek HDAL headers |
| `HISILICON_SDK` | HI3516CV6XX | `../openhisilicon` | Path to OpenIPC's openhisilicon tree (MPI headers); the vendor libraries are musl soft-float and loaded with dlopen |
| `DEBUG` | no | 0 | Set to 1 for `-O0 -g` and `HAL_DEBUG` logging |
| `V` | no | 0 | Set to 1 for verbose build output |

```
make PLATFORM=T31 clean    # clean build artifacts
make PLATFORM=T31 info     # print resolved build config
```

### HiSilicon runtime settings

The HiSilicon backend reads these when it runs, on the camera.

| Setting | Default | Meaning |
|---------|---------|---------|
| `spk_gpio=<n>` in `/etc/hisi-board.conf` | none | sysfs gpio of the speaker amp enable; no amp line when absent |
| `spk_active_low=<0\|1>` in `/etc/hisi-board.conf` | 0 | 1 when the amp is on at level 0 |
| `RSS_HISI_SPK_GPIO` | board file | overrides `spk_gpio`; -1 leaves the line alone |
| `RSS_HISI_SPK_ON` | board file | level that turns the amp on, overrides `spk_active_low` |
| `RSS_HISI_VB_CNT` | 2 | blocks in the main video buffer pool; raise it on a board with more MMZ |
| `RSS_HISI_REF_SHARE` | 1 | 0 turns off the shared encoder reconstruction buffers |
| `RSS_HISI_SENSOR_DIR` | `/usr/lib/sensors` | directory with `libsns_<sensor>.so` |

## API Overview

The public API is a single header: `include/raptor_hal.h`. All Ingenic SDK types
are abstracted behind `rss_*` types. The HAL exposes an operations vtable
(`rss_hal_ops_t`) through an opaque context.

### Factory

```c
rss_hal_ctx_t  *rss_hal_create(void);
void            rss_hal_destroy(rss_hal_ctx_t *ctx);
const rss_hal_ops_t *rss_hal_get_ops(rss_hal_ctx_t *ctx);
```

### Calling Convention

All vtable functions are invoked through `RSS_HAL_CALL`, which returns
`RSS_ERR_NOTSUP` if the function pointer is NULL (capability not available on
the target SoC).

```c
RSS_HAL_CALL(ops, isp_set_brightness, ctx, 128);
```

### Subsystems

| Subsystem | Prefix | Description |
|-----------|--------|-------------|
| System | `init`, `deinit`, `bind`, `unbind`, `sys_*` | Lifecycle, pipeline binding, register access |
| Framesource | `fs_*` | Channel create/destroy/enable, raw frame capture, crop, scaler |
| Encoder | `enc_*` | H.264/H.265/JPEG encode, rate control, GOP, IDR, NAL framing |
| ISP | `isp_*` | Image tuning (BCSH, flip, WB, AE/AWB/AF, gamma, noise reduction, WDR) |
| OSD | `osd_*` | Overlay regions (picture, cover), alpha blending, per-group control |
| ISP OSD | `isp_osd_*` | Hardware overlay in ISP pipeline (T23/T32/T40/T41) |
| Audio In | `audio_*` | AI device, PCM capture, NS/HPF/AGC/AEC, custom encoder registration |
| Audio Enc | `aenc_*` | Audio encoding pipeline |
| Audio Dec | `adec_*` | Audio decoding pipeline (backchannel) |
| Audio Out | `ao_*` | Speaker playback |
| DMIC | `dmic_*` | Digital microphone (T30/T31/T32/T40/T41) |
| GPIO | `gpio_*`, `ircut_*` | Pin control, IR-cut filter |
| IVS | `ivs_*` | Motion detection / intelligent video |
| Memory | `mem_*` | DMA alloc/free, cache flush, phys/virt translation, pool management |
| Capabilities | `get_caps` | Per-SoC feature/limit query (`rss_hal_caps_t`) |

### Key Types

- `rss_frame_t` -- encoded video frame with parsed NAL units
- `rss_audio_frame_t` -- PCM audio frame
- `rss_video_config_t` -- encoder channel configuration (codec, resolution, RC, GOP)
- `rss_fs_config_t` -- framesource channel configuration (resolution, crop, scaler)
- `rss_hal_caps_t` -- per-SoC capability flags and limits
- `rss_sensor_config_t` -- sensor driver configuration (I2C, GPIO, VIN type)

### Source Layout

```
include/raptor_hal.h     Public API (only header consumers include)
src/hal_internal.h       SDK generation macros, type shims, logging, context struct
src/hal_common.c         Vtable, factory, system lifecycle, bind/unbind
src/hal_caps.c           Per-SoC capability structs
src/hal_encoder.c        Video encoder (H.264/H.265/JPEG, NAL parsing)
src/hal_framesource.c    Framesource channels
src/hal_isp.c            ISP tuning
src/hal_audio.c          Audio input/output/encoding/decoding
src/hal_osd.c            OSD regions
src/hal_gpio.c           GPIO and IR-cut
src/hal_ivs.c            Intelligent video / motion detection
src/hal_dmic.c           Digital microphone
src/hal_memory.c         DMA memory management
```

## License

Licensed under the GNU General Public License v3.0.
