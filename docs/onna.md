# onna: the open NNA backend (T41)

`ONNA=1` (T41 only) builds the NN API (`include/raptor_hal_nn.h`) and the
`hal_jzdl_*` shim on onna, an open runtime for the T41's NNA in `src/onna/`.
It needs no venus or Magik library, no nmem reservation and no change to the
L2 split. How the model format and arithmetic were worked out is in
`docs/ojzdl-onna-provenance.md`.

- **Models:** venus `.bin` files of the QSUM kind. An onnaq text graph next to
  the model (`model.qgraph` for `model.bin`, else `model.bin.qgraph`) is
  optional; without one, onna reads the `.bin`'s own op list.
- **One model per process.** A second `hal_nn_load` is refused while a model
  is loaded.
- **Output:** byte-identical to venus on the camera.

## Core 0, and the ISP firmware thread

This backend changes the CPU affinity of two threads, one of which belongs to
the kernel. Both pins work around how the T41 behaves; neither is a tuning
choice.

### What it pins

1. **The thread that runs the model, to core 0.** The NN instructions exist
   only on core 0; on core 1 they are reserved instructions, and a thread that
   issues them there dies of `SIGILL`. `onnaq_run` pins its calling thread to
   core 0 before any NN work, and `hal_nn_load` runs its warm-up on core 0
   and then gives the loading thread its old affinity back.
2. **`isp_fw_process`, to core 0.** This is the kernel thread of the ISP driver
   (`tx-isp-t41.ko`) that runs the ISP firmware. `hal_nn_load` pins it, and
   so does `hal_nn_isp_check` (see "ISP restarts" below). The code is
   `nna_pin_isp_core0()` in `src/hal_ivs_nna_pin.h`: it scans `/proc/*/comm` for
   the thread, then calls `sched_setaffinity`. The venus/Uranus backend uses
   the same helper.

### Why

The ISP firmware's in-kernel code (for example `tisp_tmo_fpga`) uses MXU3. If
core 0 runs NN instructions while core 1 runs that MXU3 code, both cores can
stall, and then the watchdog resets the SoC. With `isp_fw_process` pinned to
core 0, the two never run at the same time.

### What breaks without it

The camera resets: a hardware watchdog reset, not a crash of the process.
After the reboot, dmesg starts with `CPU0 RESET ERROR PC:` / `CPU1 RESET ERROR
PC:` lines, and the PCs are in the ISP module. How quickly it happens depends
on the load:

- A stress loop of NN and MXU3 work with the ISP thread unpinned resets a
  Wyze Cam v4 within seconds; pinned, it runs clean.
- An NN daemon that kept running onna after rvd restarted, so that the new
  `isp_fw_process` was never pinned, reset a Wyze Cam v4 about 1¾ minutes
  after the restart (CPU1's PC in tx-isp). This case is why
  `hal_nn_isp_check` exists.

`ONNA_NO_ISP_PIN=1` in the environment turns the `isp_fw_process` pin off.
It is meant only for reproducing the reset.

### ISP restarts

When the ISP's owner restarts (`raptorctl rvd restart`), the ISP driver
starts a new `isp_fw_process`. Kernel threads inherit kthreadd's affinity, so
the new thread may run on both cores.

- **NN in the same process as the ISP** (rvd's in-process detector through the
  `hal_jzdl_*` shim): the model reloads with rvd, and the load pins the new
  thread.
- **NN in another process that outlives the ISP's owner** (an NN daemon reading
  rvd's frame ring): nothing reloads, so the daemon must call
  `hal_nn_isp_check()` whenever its frame source (re)appears, and every few
  seconds as a backstop. The call is a `/proc` scan plus one
  `sched_setaffinity`. raptor's rai does both: on every ring reopen, and every
  5 s.

In both cases the new thread runs unpinned for a short window after the
restart, before the pin. No NN work runs in that window: the model is still
loading, or the daemon has no frames until it reopens the ring. The window's
length is in the hardware results below.

### Requirements and limits

- Moving another task's affinity needs root (`CAP_SYS_NICE`), which the
  raptor daemons have.
- While the model runs, the ISP firmware shares core 0 with it. On the Wyze
  Cam v4, streams keep their frame rate with the detector running.
- This is a workaround for a hazard in vendor firmware. It stays until the
  kernel side makes it unnecessary, for example an ISP driver that keeps its
  firmware thread on core 0 itself. Remove it only after a restart loop like
  the one below passes without it.

### Hardware results

Wyze Cam v4 (T41NQ, os04d10), 2026-12-13, yoloxt (416x320, 3 classes) on
onna, detect interval 500 ms. Each step: `raptorctl rvd restart`; poll the new
`isp_fw_process` every second (`Cpus_allowed_list` in `/proc/<pid>/status`);
a reset would show as uptime going backwards and as `RESET ERROR` lines in
dmesg.

| Path | Restarts | Period | New thread first seen | On core 0 after | Resets |
|------|---------:|-------:|-----------------------|-----------------|-------:|
| rvd's in-process detector (shim), the camera's image | 20 | 60 s | 0-1 (2), 0 (18) | 1-2 s, every time | 0 |
| rvd `algorithm = ring` + rai (raptor #128 + #129) | 30 | 90 s | 0-1 (30) | 6-7 s, every time | 0 |

- **Shim:** each restart reloads the model, and the load pins the new
  thread, usually before the first poll sees it.
- **rai:** one rai process ran through all 30 restarts: 4,952 runs, 130.7 ms
  mean, RSS 15.9 MB (peak 16.5 MB). Each time it logged `ring nn replaced
  (rvd restarted): reopening`, and the reopen re-pinned the new thread. The
  6-7 s is rvd's start-up until the ring is back; rai runs no model while
  the ring is gone. The sub stream stayed at 25 fps.
- Without `hal_nn_isp_check`, the same rai setup reset this camera about
  1¾ minutes after a single rvd restart (see "What breaks without it").
