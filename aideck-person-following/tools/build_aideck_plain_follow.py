"""Build a separate, motor-free GAP8 diagnostic image from the shipped app.

The generated application/ tree is never modified. The board image can later
be flashed with cfloader after physical safety checks have been completed.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import subprocess
import tempfile
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "application/validation/manifest.json"
INPUT_BYTES = 128 * 128
BOARD_IMAGE = Path("BUILD/GAP8_V2/GCC_RISCV_FREERTOS/target.board.devices.flash.img")
CPX_VENDOR = ROOT / "hardware/plain_follow_aideck/vendor/cpx"
CPX_COMMIT = "70b84590baa0a5fa7b98ea98842ed407de4dabd6"


def camera_layout(max_frames, image_every):
    for value in (max_frames, image_every):
        if type(value) is not int or not 0 <= value <= 0xfffffffe:
            raise ValueError("camera settings must be integers in 0..4294967294")
    return {"width": 324, "height": 244, "input": [128, 128],
            "protocol": "PFV1", "max_frames_per_boot": max_frames,
            "continuous": max_frames == 0, "image_every": image_every,
            "frame_id_wrap": "stop before reuse", "sensor_age_known": False}


def digest(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True,
                        help="new or empty directory for flash image and build report")
    parser.add_argument("--input", type=Path, default=ROOT / "application/hex/inputs.hex",
                        help="exactly 16384 staged uint8 bytes")
    parser.add_argument("--platform", choices=("board", "gvsoc"), default="board")
    parser.add_argument("--mode", choices=("golden", "alive", "memory", "camera"), default="golden",
                        help="fixed-input network, CPX/LED heartbeat, or memory/file checks")
    parser.add_argument("--camera-fixture", type=Path,
                        help="324x244 raw grayscale fixture for camera-mode GVSOC")
    parser.add_argument("--camera-max-frames", type=int, default=120,
                        help="board camera limit; 0 continues until ID exhaustion (default: 120)")
    parser.add_argument("--camera-image-every", type=int,
                        help="send raw/input at IDs 1,1+N,...; 0 tensors only (default: 1 for PFV1)")
    parser.add_argument("--camera-yaw-bench", action="store_true",
                        help="report onboard yaw intent over the STM32 console without Wi-Fi or motor commands")
    parser.add_argument("--run-gvsoc", action="store_true",
                        help="run the built image and save its console transcript")
    args = parser.parse_args()
    if args.camera_yaw_bench and (args.mode != "camera" or args.platform != "board"):
        parser.error("--camera-yaw-bench requires --mode camera --platform board")
    if args.camera_image_every is None:
        args.camera_image_every = 0 if args.camera_yaw_bench else 1
    if args.camera_yaw_bench and args.camera_image_every != 0:
        parser.error("--camera-yaw-bench does not send images")
    try:
        layout = camera_layout(args.camera_max_frames, args.camera_image_every)
    except ValueError as error:
        parser.error(str(error))
    if args.camera_yaw_bench:
        layout["protocol"] = "CPX_CONSOLE"
    if args.mode != "camera" and (args.camera_max_frames != 120 or args.camera_image_every != 1):
        parser.error("camera runtime settings require --mode camera")
    if args.platform == "gvsoc" and (args.camera_max_frames != 120 or args.camera_image_every != 1):
        parser.error("camera runtime settings apply to the physical board loop, not GVSOC fixtures")
    if args.run_gvsoc and args.platform != "gvsoc":
        parser.error("--run-gvsoc requires --platform gvsoc")
    if args.mode == "alive" and args.platform != "board":
        parser.error("--mode alive requires --platform board; CPX is physical")
    if args.mode == "camera" and args.platform == "gvsoc" and args.camera_fixture is None:
        parser.error("camera-mode GVSOC requires --camera-fixture")
    if args.camera_fixture is not None and args.mode != "camera":
        parser.error("--camera-fixture requires --mode camera")
    fixture = args.camera_fixture.read_bytes() if args.camera_fixture is not None else None
    if fixture is not None and len(fixture) != 324 * 244:
        parser.error("camera fixture must be exactly 79056 bytes")
    if fixture is not None:
        from crazysim_frame import stage_grayscale_frame
        raw = stage_grayscale_frame(fixture, 324, 244)
    else:
        raw = args.input.read_bytes() if args.mode not in ("alive", "camera") else None
    if raw is not None and len(raw) != INPUT_BYTES:
        parser.error(f"input must be {INPUT_BYTES} bytes, got {len(raw)}")
    output = args.output.resolve()
    if output.exists() and any(output.iterdir()):
        parser.error(f"output directory must be empty: {output}")
    # OTA images start after the AI Deck second-stage bootloader. GVSOC
    # loads its flash image at zero, so its filesystem needs no offset.
    filesystem_offset = 0x40000 if args.platform == "board" else 0
    manifest = json.loads(MANIFEST.read_text())
    sdk_image = manifest["gvsoc"]["docker_image"]
    io_mode = "uart" if args.platform == "board" else "host"
    file_manifest = []
    if args.mode == "memory":
        paths = [ROOT / "application/hex" / f"BNReluConvolution{i}_weights.hex"
                 for i in range(7)]
        paths += [ROOT / "application/hex/FullyConnected8_weights.hex", args.input]
        for i, path in enumerate(paths):
            data = path.read_bytes()
            file_manifest.append({"index": i,
                "name": path.name if i < 8 else "inputs.hex",
                "bytes": len(data), "sha256": digest(data),
                "fnv1a32": f"{fnv1a32(data):08x}"})

    subprocess.run(["python3", str(ROOT / "tools/verify_plain_follow_handoff.py")],
                   check=True, cwd=ROOT)
    with tempfile.TemporaryDirectory(prefix="plain-follow-aideck-") as directory:
        working = Path(directory) / "application"
        if args.mode in ("golden", "camera"):
            shutil.copytree(ROOT / "application", working,
                        ignore=shutil.ignore_patterns("BUILD", "build_*.log"))
        else:
            (working / "src").mkdir(parents=True)
            (working / "Makefile").write_text(
                "APP = main\nAPP_SRCS = src/main.c\n"
                "APP_CFLAGS += -O2 -g -DCONFIG_NO_CLUSTER=1\n"
                "APP_LDFLAGS += -Wl,--print-memory-usage\n"
                "include $(RULES_DIR)/pmsis_rules.mk\n")
            if args.mode == "memory":
                (working / "hex").mkdir()
                for spec, path in zip(file_manifest, paths):
                    shutil.copyfile(path, working / "hex" / spec["name"])
                with (working / "src/file_specs.h").open("w") as header:
                    header.write("#include <stdint.h>\n#define FILE_COUNT 9u\n"
                        "static const struct {const char *name; uint32_t size, fnv1a32;} file_specs[] = {\n")
                    for spec in file_manifest:
                        header.write(f'  {{"{spec["name"]}", {spec["bytes"]}u, 0x{spec["fnv1a32"]}u}},\n')
                    header.write("};\n")
                path = working / "Makefile"
                readfs = "APP_CFLAGS += -DFS_READ_FS\nREADFS_FILES += " + " ".join(
                    f'hex/{spec["name"]}' for spec in file_manifest) + "\n"
                path.write_text(path.read_text().replace(
                    "include $(RULES_DIR)/pmsis_rules.mk", readfs +
                    "include $(RULES_DIR)/pmsis_rules.mk"))
        # DORY's generated PULP OS header conflicts with FreeRTOS HAL. Adapt
        # the working copy to PMSIS and use polled DMA; GVSOC tensor parity
        # must be checked again for this runtime before a board flash.
        for source in (*working.glob("src/*.c"), *working.glob("inc/*.h")):
            original_source = source.read_text()
            adapted_source = original_source.replace('#include "pulp.h"',
                                                     '#include "pmsis.h"')
            if adapted_source != original_source:
                source.write_text(adapted_source)
        if args.mode in ("golden", "camera"):
            dma_source = working / "src/dory_dma.c"
            dma_text = dma_source.read_text()
            dma_event = "#define MCHAN_EVENT\n//#define MCHAN_POLLED"
            if dma_text.count(dma_event) != 1:
                raise RuntimeError("unexpected DORY DMA event configuration")
            dma_source.write_text(
                '#include "archi/chips/gap/memory_map.h"\n'
                '#include "archi/chips/gap/properties.h"\n'
                + dma_text.replace(dma_event,
                                   "//#define MCHAN_EVENT\n#define MCHAN_POLLED"))
            network = working / "src/network.c"
            text = network.read_text()
            replacements = {
                '  if (pi_cluster_open(&cluster_dev))\n    return;':
                '  pf_set_stage("cluster_open");\n  if (pi_cluster_open(&cluster_dev))\n    pf_abort(31);',
                '  pi_cluster_send_task_to_cl(&cluster_dev, &cluster_task);':
                '  pf_set_stage("cluster_execute");\n  pi_cluster_send_task_to_cl(&cluster_dev, &cluster_task);\n  pf_set_stage("cluster_returned");',
                '  pi_cluster_close(&token.cluster_dev);':
                '  pf_set_stage("cluster_close");\n  pi_cluster_close(&token.cluster_dev);',
                '  for (int i = 0; i < 9; i++) {':
                '  for (int i = 0; i < 9; i++) {\n    pf_set_layer(i);',
            }
            for old, new in replacements.items():
                if text.count(old) != 1:
                    raise RuntimeError("unexpected generated network diagnostic hook")
                text = text.replace(old, new)
            declarations = ('extern void pf_set_stage(const char *);\n'
                'extern void pf_set_layer(unsigned);\n'
                'extern void pf_abort(unsigned) __attribute__((noreturn));\n')
            network.write_text(declarations + text)
            memory = working / "src/mem.c"
            text = memory.read_text()
            for code in range(1, 5):
                marker = f"pmsis_exit(-{code});"
                if text.count(marker) != 1:
                    raise RuntimeError("unexpected generated memory error path")
                text = text.replace(marker, f"pf_abort({20 + code});")
            marker = "    const size_t read_bytes = pi_fs_read(fd, buffer, BUFFER_SIZE);"
            if text.count(marker) != 1:
                raise RuntimeError("unexpected generated file-read loop")
            text = text.replace("  return offset;", "  pi_fs_close(fd);\n  return offset;")
            if args.mode == "camera":
                text = ('#include "bsp/partition.h"\n'
                    'extern void pf_flash_probe(uint32_t, uint32_t, int);\n'
                    'PI_L2 static uint32_t pf_flash_words[8];\n' + text)
                text = text.replace('  /* Open filesystem on flash. */',
                    '  pi_flash_read(&flash, FS_PARTITIONTABLE_OFFSET, pf_flash_words, 16);\n'
                    '  uint32_t pf_size = pf_flash_words[0];\n'
                    '  pi_flash_read(&flash, FS_PARTITIONTABLE_OFFSET + pf_size, pf_flash_words, 32);\n'
                    '  uint32_t pf_magic = pf_flash_words[0];\n'
                    '  pi_partition_table_t pf_table = NULL;\n'
                    '  int pf_rc = pi_partition_table_load(&flash, &pf_table);\n'
                    '  pf_flash_probe(pf_size, pf_magic, pf_rc);\n'
                    '  if (pf_rc == 0) pi_partition_table_free(pf_table);\n'
                    '  /* Open filesystem on flash. */')
            memory.write_text(declarations + text.replace(marker,
                "    const int32_t read_bytes = pi_fs_read(fd, buffer, BUFFER_SIZE);\n"
                "    if (read_bytes <= 0 || read_bytes > BUFFER_SIZE) pf_abort(25);"))
        entrypoint = {"golden": "main.c", "alive": "alive.c", "memory": "memory.c", "camera": "camera.c"}[args.mode]
        shutil.copyfile(ROOT / "hardware/plain_follow_aideck" / entrypoint,
                        working / "src/main.c")
        shutil.copytree(CPX_VENDOR, working / "vendor/cpx")
        makefile = working / "Makefile"
        original = makefile.read_text()
        if args.mode in ("golden", "camera"):
            # Match the passing memory diagnostic while isolating the physical
            # ReadFS failure seen with the generated app's whole-program LTO.
            if original.count("-flto") != 2:
                raise RuntimeError("unexpected generated LTO build flags")
            original = original.replace(" -flto", "")
        if args.mode == "camera":
            camera_headers = ["preprocess.h", "resize_coeffs.h", "wifi.h", "camera_runtime.h"]
            if args.camera_yaw_bench:
                camera_headers.append("yaw_intent.h")
            for name in camera_headers:
                shutil.copyfile(ROOT / "hardware/plain_follow_aideck" / name,
                                working / "src" / name)
            if fixture is not None:
                (working / "hex/camera_fixture.bin").write_bytes(fixture)
                original = original.replace("include $(RULES_DIR)/pmsis_rules.mk",
                    "READFS_FILES += hex/camera_fixture.bin\ninclude $(RULES_DIR)/pmsis_rules.mk")
        marker = "include $(RULES_DIR)/pmsis_rules.mk"
        if original.count(marker) != 1:
            raise RuntimeError("unexpected generated Makefile; cannot add CPX")
        queue_size = 2 if args.mode == "camera" else 5
        camera_flags = (f"APP_CFLAGS += -DPF_CAMERA_MAX_FRAMES={args.camera_max_frames}u "
                        f"-DPF_CAMERA_IMAGE_EVERY={args.camera_image_every}u\n"
                        if args.mode == "camera" else "")
        if args.camera_yaw_bench:
            camera_flags += "APP_CFLAGS += -DPF_CAMERA_YAW_BENCH\n"
        makefile.write_text(original.replace(marker,
            f"io = {io_mode}\n"
            "PMSIS_OS = freertos\n"
            "APP_SRCS += vendor/cpx/src/com.c vendor/cpx/src/cpx.c\n"
            f"APP_CFLAGS += -DFS_PARTITIONTABLE_OFFSET={filesystem_offset:#x} "
            "-Ivendor/cpx/inc "
            "-I/gap_sdk/gap8/rtos/pulp/archi_pulp/include "
            "-DconfigUSE_TIMERS=1 "
            f"-DINCLUDE_xTimerPendFunctionCall=1 -DTXQ_SIZE={queue_size} -DRXQ_SIZE={queue_size}\n\n"
            + camera_flags + marker))
        if raw is not None:
            (working / "hex/inputs.hex").write_bytes(raw)
        # SDK `all` includes `flash_fs` on platform=board. Build/image only.
        commands = ["source /gap_sdk/configs/ai_deck.sh",
                    f"make clean build platform={args.platform} io={io_mode}",
                    f"make image platform={args.platform} io={io_mode}"]
        if args.run_gvsoc:
            commands.append("make run platform=gvsoc io=host")
        run = subprocess.run(
            ["docker", "run", "--rm", "--network", "none",
             "--user", f"{os.getuid()}:{os.getgid()}", "--mount",
             f"type=bind,src={working},dst=/work", "-w", "/work",
             sdk_image, "bash", "-lc", "set -eo pipefail; " + "; ".join(commands)],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
            timeout=1200,
        )
        output.mkdir(parents=True, exist_ok=True)
        (output / "build.log").write_text(run.stdout)
        if run.returncode:
            raise RuntimeError(f"GAP8 build failed ({run.returncode}); see {output / 'build.log'}")
        image_path = working / BOARD_IMAGE
        if not image_path.is_file():
            raise RuntimeError(f"SDK did not emit expected flash image: {image_path}")
        dst = output / "target.board.devices.flash.img"
        shutil.copyfile(image_path, dst)
        shutil.copyfile(working / BOARD_IMAGE.parent / "main", output / "main.elf")
        shutil.copyfile(makefile, output / "diagnostic.Makefile")
        shutil.copyfile(working / "src/main.c", output / "diagnostic.main.c")
        if args.mode == "memory":
            shutil.copyfile(working / "src/file_specs.h", output / "file_specs.h")
        runtime_sources = {}
        if args.mode in ("golden", "camera"):
            for name in ("network.c", "mem.c", "dory_dma.c"):
                data = (working / "src" / name).read_bytes()
                (output / ("adapted." + name)).write_bytes(data)
                runtime_sources[name] = digest(data)
        if args.mode == "camera":
            for name in camera_headers:
                data = (working / "src" / name).read_bytes()
                (output / name).write_bytes(data)
                runtime_sources[name] = digest(data)
        report = {
            "built_utc": datetime.now(timezone.utc).isoformat(),
            "platform": args.platform,
            "mode": {"golden": "golden_input_cpx_diagnostic", "alive": "cpx_alive",
                     "memory": "memory_cpx_diagnostic", "camera": "stationary_camera"}[args.mode],
            "camera_yaw_bench": args.camera_yaw_bench,
            "camera_fixture_sha256": digest(fixture) if fixture is not None else None,
            "camera_layout": layout if args.mode == "camera" else None,
            "cpx_queue_size": queue_size,
            "files": file_manifest,
            "runtime_source_sha256": runtime_sources,
            "io_mode": io_mode,
            "link_time_optimization": False,
            "entrypoint_sha256": digest((working / "src/main.c").read_bytes()),
            "cpx_vendor_commit": CPX_COMMIT,
            "sdk_image": sdk_image,
            "filesystem_flash_offset": filesystem_offset,
            "input_sha256": digest(raw) if raw is not None else None,
            "input_fnv1a32": f"{fnv1a32(raw):08x}" if raw is not None else None,
            "input_bytes": len(raw) if raw is not None else None,
            "flash_image_sha256": digest(dst.read_bytes()),
            "flash_image_bytes": dst.stat().st_size,
            "expected_golden_tensor": manifest["expected_output"]
                if args.mode == "golden" and digest(raw) == manifest["artifacts"]["hex/inputs.hex"] else None,
        }
        (output / "build.json").write_text(json.dumps(report, indent=2) + "\n")
        print(f"Built {dst} ({dst.stat().st_size} bytes)")
        print(f"Input SHA256: {report['input_sha256']}")
        print("No board was flashed.")


def fnv1a32(data: bytes) -> int:
    value = 2166136261
    for byte in data:
        value = ((value ^ byte) * 16777619) & 0xFFFFFFFF
    return value


if __name__ == "__main__":
    main()
