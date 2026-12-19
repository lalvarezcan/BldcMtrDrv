#!/usr/bin/env python3
"""
@file    export_target.py
@brief   Minimal Target & SBC Project Exporter for BldcMtrDrv.

Copies ONLY the exact folders and files required to build and run BldcMtrDrv
for a selected target platform and Gate Driver / SBC:

  Targets:
    - ra4m1    : Renesas RA4M1 Cortex-M4 standalone firmware (FSP + linker + build scripts)
    - stm32g431 : STMicroelectronics NUCLEO-G431RB Cortex-M4 standalone firmware (bare-metal + linker + build scripts)
    - host_sim : Host PC SIL simulator + BldcMtrDrv Studio web/desktop UI

  SBC / Gate Driver options:
    - tle9563  : Infineon TLE9563-3QX SPI SBC adapter + vendor stack
    - discrete : Discrete 6-MOSFET bridge gate-driver adapter (no SPI)

Run without arguments for an interactive selection menu, or pass CLI flags.
"""

import argparse
import re
import shutil
import sys
from pathlib import Path

TOOL_DIR = Path(__file__).resolve().parent
REPO_ROOT = TOOL_DIR.parent.parent

TARGETS = {
    "ra4m1": {
        "cmake_port": "ra4m1_fsp",
        "label": "Renesas RA4M1 (Cortex-M4 Standalone + FSP)",
        "dirs": [
            ("Bsw/ra4m1_fsp", "Bsw"),
            ("CplxDrv/BldcMtrDrv/Bsp/ra4m1_tle9563", "CplxDrv/BldcMtrDrv/Bsp"),
        ],
        "files": [
            ("Tools/Build/arm-none-eabi-ra4m1.cmake", "Tools/Build/arm-none-eabi.cmake"),
            ("Tools/Build/build_ra4m1.cmd", "Tools/Build/build.cmd"),
            ("Tools/Build/build_ra4m1.ps1", "Tools/Build/build.ps1"),
            ("Tools/Build/flash_e2lite.ps1", "Tools/Build/flash_e2lite.ps1"),
        ],
        # Strip MCU prefixes from exported filenames (vendor fsp/ & ra_gen/ untouched)
        "file_renames": {
            "Bsw/Ra4m1_BldcMtrDrv_Hal.c": "Bsw/BldcMtrDrv_Hal.c",
            "Bsw/Ra4m1_Main.c": "Bsw/Main.c",
            "Bsw/Ra4m1_Startup.c": "Bsw/Startup.c",
            "Bsw/linker/ra4m1_standalone.ld": "Bsw/linker/standalone.ld",
            "CplxDrv/BldcMtrDrv/Bsp/Bsp_Ra4m1Pins.h": "CplxDrv/BldcMtrDrv/Bsp/Bsp_Pins.h",
            "CplxDrv/BldcMtrDrv/Bsp/Bsp_Ra4m1Tle9563.c": "CplxDrv/BldcMtrDrv/Bsp/Bsp_Board.c",
        },
        # Update #includes, CMakeLists.txt, and build scripts for stripped names
        "text_patches": [
            ("Bsp_Ra4m1Pins.h", "Bsp_Pins.h"),
            ("Bsw/ra4m1_fsp/linker/ra4m1_standalone.ld", "Bsw/linker/standalone.ld"),
            ("Bsw/ra4m1_fsp/Ra4m1_BldcMtrDrv_Hal.c", "Bsw/BldcMtrDrv_Hal.c"),
            ("Bsw/ra4m1_fsp/Ra4m1_Main.c", "Bsw/Main.c"),
            ("Bsw/ra4m1_fsp/Ra4m1_Startup.c", "Bsw/Startup.c"),
            ("Bsw/ra4m1_fsp/fsp", "Bsw/fsp"),
            ("Bsw/ra4m1_fsp/ra_gen", "Bsw/ra_gen"),
            ("CplxDrv/BldcMtrDrv/Bsp/ra4m1_tle9563/Bsp_Ra4m1Tle9563.c", "CplxDrv/BldcMtrDrv/Bsp/Bsp_Board.c"),
            ("${CPLXDRV_DIR}/Bsp/ra4m1_tle9563", "${CPLXDRV_DIR}/Bsp"),
            ("arm-none-eabi-ra4m1.cmake", "arm-none-eabi.cmake"),
            ("build_ra4m1.ps1", "build.ps1"),
        ],
        "patch_files": [
            "CMakeLists.txt",
            "Bsw/BldcMtrDrv_Hal.c",
            "Bsw/Main.c",
            "Bsw/ra_gen/hal_data.c",
            "Bsw/ra_gen/pin_data.c",
            "CplxDrv/BldcMtrDrv/Bsp/Bsp_Board.c",
            "Tools/Build/build.cmd",
            "Tools/Build/build.ps1",
        ],
        "build_hint": (
            "cmake -S . -B build -G Ninja "
            "-DCMAKE_TOOLCHAIN_FILE=Tools/Build/arm-none-eabi.cmake "
            "-DBLDCMTRDRV_PORT=ra4m1_fsp -DBLDCMTRDRV_GATEDRV={sbc}\n"
            "cmake --build build"
        ),
    },
    "stm32g431": {
        "cmake_port": "stm32g431rb",
        "label": "STMicroelectronics NUCLEO-G431RB (STM32G431RBT6 Cortex-M4F Standalone)",
        "dirs": [
            ("Bsw/stm32g431rb", "Bsw"),
            ("CplxDrv/BldcMtrDrv/Bsp/stm32g431rb", "CplxDrv/BldcMtrDrv/Bsp"),
        ],
        "files": [
            ("Tools/Build/arm-none-eabi-stm32g431.cmake", "Tools/Build/arm-none-eabi.cmake"),
            ("Tools/Build/build_stm32g431.cmd", "Tools/Build/build.cmd"),
            ("Tools/Build/build_stm32g431.ps1", "Tools/Build/build.ps1"),
        ],
        "file_renames": {
            "Bsw/Stm32g431_BldcMtrDrv_Hal.c": "Bsw/BldcMtrDrv_Hal.c",
            "Bsw/Stm32g431_Main.c": "Bsw/Main.c",
            "Bsw/Stm32g431_Startup.c": "Bsw/Startup.c",
            "Bsw/linker/stm32g431rb_standalone.ld": "Bsw/linker/standalone.ld",
            "CplxDrv/BldcMtrDrv/Bsp/Bsp_NucleoG431Pins.h": "CplxDrv/BldcMtrDrv/Bsp/Bsp_Pins.h",
            "CplxDrv/BldcMtrDrv/Bsp/Bsp_NucleoG431Tle9563.c": "CplxDrv/BldcMtrDrv/Bsp/Bsp_Board.c",
        },
        "text_patches": [
            ("Bsp_NucleoG431Pins.h", "Bsp_Pins.h"),
            ("Bsw/stm32g431rb/linker/stm32g431rb_standalone.ld", "Bsw/linker/standalone.ld"),
            ("Bsw/stm32g431rb/Stm32g431_BldcMtrDrv_Hal.c", "Bsw/BldcMtrDrv_Hal.c"),
            ("Bsw/stm32g431rb/Stm32g431_Main.c", "Bsw/Main.c"),
            ("Bsw/stm32g431rb/Stm32g431_Startup.c", "Bsw/Startup.c"),
            ("${CMAKE_CURRENT_SOURCE_DIR}/Bsw/stm32g431rb/cmsis", "${CMAKE_CURRENT_SOURCE_DIR}/Bsw/cmsis"),
            ("${CMAKE_CURRENT_SOURCE_DIR}/Bsw/stm32g431rb/ll", "${CMAKE_CURRENT_SOURCE_DIR}/Bsw/ll"),
            ("${CMAKE_CURRENT_SOURCE_DIR}/Bsw/stm32g431rb", "${CMAKE_CURRENT_SOURCE_DIR}/Bsw"),
            ("CplxDrv/BldcMtrDrv/Bsp/stm32g431rb/Bsp_NucleoG431Tle9563.c", "CplxDrv/BldcMtrDrv/Bsp/Bsp_Board.c"),
            ("${CPLXDRV_DIR}/Bsp/stm32g431rb", "${CPLXDRV_DIR}/Bsp"),
            ("arm-none-eabi-stm32g431.cmake", "arm-none-eabi.cmake"),
            ("build_stm32g431.ps1", "build.ps1"),
        ],
        "patch_files": [
            "CMakeLists.txt",
            "Bsw/BldcMtrDrv_Hal.c",
            "Bsw/Main.c",
            "CplxDrv/BldcMtrDrv/Bsp/Bsp_Board.c",
            "Tools/Build/build.cmd",
            "Tools/Build/build.ps1",
        ],
        "build_hint": (
            "cmake -S . -B build -G Ninja "
            "-DCMAKE_TOOLCHAIN_FILE=Tools/Build/arm-none-eabi.cmake "
            "-DBLDCMTRDRV_PORT=stm32g431rb -DBLDCMTRDRV_GATEDRV={sbc}\n"
            "cmake --build build"
        ),
    },
    "host_sim": {
        "cmake_port": "host_sim",
        "label": "Host PC SIL Simulator + BldcMtrDrv Studio",
        "dirs": [
            ("Bsw/host_sim", "Bsw/host_sim"),
            ("CplxDrv/BldcMtrDrv/Bsp/host_sim", "CplxDrv/BldcMtrDrv/Bsp/host_sim"),
            ("Tools/SimServer", "Tools/SimServer"),
        ],
        "files": [
            ("BldcMtrDrv_Studio.cmd", "BldcMtrDrv_Studio.cmd"),
        ],
        "file_renames": {},
        "text_patches": [],
        "patch_files": [],
        "build_hint": (
            "cmake -S . -B build -DBLDCMTRDRV_PORT=host_sim -DBLDCMTRDRV_GATEDRV={sbc}\n"
            "cmake --build build\n"
            "BldcMtrDrv_Studio.cmd"
        ),
    },
}

SBCS = {
    "tle9563": {
        "label": "Infineon TLE9563-3QX (SPI SBC + Gate Driver + CSA -> exported under CplxDrv/BldcMtrDrv/Sbc/)",
        "dirs": [("CplxDrv/BldcMtrDrv/GateDrv/tle9563", "CplxDrv/BldcMtrDrv/Sbc/tle9563")],
    },
    "discrete": {
        "label": "Discrete Gate Driver (GPIO Enable + Fault Pin, Zero SPI -> CplxDrv/BldcMtrDrv/GateDrv/)",
        "dirs": [("CplxDrv/BldcMtrDrv/GateDrv/discrete", "CplxDrv/BldcMtrDrv/GateDrv/discrete")],
    },
}

COMMON_DIRS = [
    ("CplxDrv/BldcMtrDrv/Cfg", "CplxDrv/BldcMtrDrv/Cfg"),
    ("CplxDrv/BldcMtrDrv/Core", "CplxDrv/BldcMtrDrv/Core"),
    ("CplxDrv/BldcMtrDrv/Hal", "CplxDrv/BldcMtrDrv/Hal"),
    ("Os", "Os"),
]

COMMON_FILES = [
    ("CplxDrv/BldcMtrDrv/Bsp/Bsp_Board.h", "CplxDrv/BldcMtrDrv/Bsp/Bsp_Board.h"),
    ("CplxDrv/BldcMtrDrv/BldcMtrDrv.c", "CplxDrv/BldcMtrDrv/BldcMtrDrv.c"),
    ("CMakeLists.txt", "CMakeLists.txt"),
]

IGNORE_NAMES = {"__pycache__", ".DS_Store", "Thumbs.db"}


def prompt_choice(title: str, options: list) -> str:
    print(f"\n{title}")
    for idx, (key, desc) in enumerate(options, start=1):
        print(f"  [{idx}] {key:<10} - {desc}")
    while True:
        raw = input("Select option number: ").strip()
        if raw.isdigit():
            i = int(raw) - 1
            if 0 <= i < len(options):
                return options[i][0]
        if raw in {k for k, _ in options}:
            return raw
        print("Invalid selection. Please enter a valid number.")


def copy_tree(src: Path, dst: Path, dry_run: bool) -> int:
    count = 0
    for item in sorted(src.rglob("*")):
        if any(part in IGNORE_NAMES for part in item.parts):
            continue
        rel = item.relative_to(src)
        target_path = dst / rel
        if item.is_dir():
            if not dry_run:
                target_path.mkdir(parents=True, exist_ok=True)
        else:
            if not dry_run:
                target_path.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(item, target_path)
            count += 1
    return count


def copy_single_file(src: Path, dst: Path, dry_run: bool) -> int:
    if not src.exists():
        raise FileNotFoundError(f"Required source file not found: {src}")
    if not dry_run:
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
    return 1


def patch_exported_cmakelists(cmake_path: Path, cmake_port: str, sbc: str):
    """Set default BLDCMTRDRV_PORT and BLDCMTRDRV_GATEDRV cache values for the exported package."""
    text = cmake_path.read_text(encoding="utf-8")
    text = re.sub(
        r'(set\(BLDCMTRDRV_PORT\s+)"[^"]+"',
        rf'\1"{cmake_port}"',
        text,
        count=1,
    )
    text = re.sub(
        r'(set\(BLDCMTRDRV_GATEDRV\s+)"[^"]+"',
        rf'\1"{sbc}"',
        text,
        count=1,
    )
    cmake_path.write_text(text, encoding="utf-8")


def write_manifest(out_dir: Path, target: str, sbc: str, copied_dirs: list, copied_files: list, with_tests: bool):
    t_info = TARGETS[target]
    s_info = SBCS[sbc]
    build_cmd = t_info["build_hint"].format(sbc=sbc)
    lines = [
        "BldcMtrDrv Minimal Target Export",
        "================================",
        f"Target : {target} ({t_info['label']})",
        f"SBC    : {sbc} ({s_info['label']})",
        f"Tests  : {'Included (both SBC adapters copied for CTest)' if with_tests else 'Excluded'}",
        "",
        "Included Directories:",
        *[f"  - {d}/" for d in copied_dirs],
        "",
        "Included Files:",
        *[f"  - {f}" for f in copied_files],
        "",
        "Build / Run Commands:",
        *[f"  {line}" for line in build_cmd.splitlines()],
        "",
    ]
    (out_dir / "EXPORT_MANIFEST.txt").write_text("\n".join(lines), encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Export a minimal, self-contained BldcMtrDrv project for RA4M1, NUCLEO-G431RB, or Host-Sim with the selected SBC."
    )
    parser.add_argument("-t", "--target", choices=list(TARGETS.keys()), help="Target platform: ra4m1 | stm32g431 | host_sim")
    parser.add_argument("-s", "--sbc", choices=list(SBCS.keys()), help="Gate driver / SBC: tle9563 | discrete")
    parser.add_argument("-o", "--out", help="Destination directory (default: Export/BldcMtrDrv_<target>_<sbc>)")
    parser.add_argument("--with-tests", action="store_true", help="Include Tests/ (host_sim only; also copies both SBC adapters for full CTest suite)")
    parser.add_argument("--clean", action="store_true", help="Delete destination directory before exporting if it exists")
    parser.add_argument("--dry-run", action="store_true", help="Show what would be copied without writing files")
    args = parser.parse_args()

    interactive = (args.target is None or args.sbc is None)

    target = args.target or prompt_choice(
        "1. Select Target Platform:",
        [(k, v["label"]) for k, v in TARGETS.items()],
    )
    sbc = args.sbc or prompt_choice(
        "2. Select Gate Driver / SBC:",
        [(k, v["label"]) for k, v in SBCS.items()],
    )

    default_out = REPO_ROOT / "Export" / f"BldcMtrDrv_{target}_{sbc}"
    if args.out:
        out_dir = Path(args.out).resolve()
    elif interactive:
        raw_out = input(f"\n3. Output folder [Enter for default: {default_out}]: ").strip()
        out_dir = Path(raw_out).resolve() if raw_out else default_out
    else:
        out_dir = default_out

    with_tests = bool(args.with_tests and target == "host_sim")

    # Assemble minimal directory and file lists
    dirs_to_copy = list(COMMON_DIRS) + list(SBCS[sbc]["dirs"]) + list(TARGETS[target]["dirs"])
    files_to_copy = list(COMMON_FILES) + list(TARGETS[target]["files"])

    if with_tests:
        dirs_to_copy.append(("Tests", "Tests"))
        for s_key, s_val in SBCS.items():
            for pair in s_val["dirs"]:
                if pair not in dirs_to_copy:
                    dirs_to_copy.append(pair)

    print("\n=== BldcMtrDrv Minimal Export ===")
    print(f"  Target : {target} ({TARGETS[target]['label']})")
    print(f"  SBC    : {sbc} ({SBCS[sbc]['label']})")
    print(f"  Output : {out_dir}")
    if args.dry_run:
        print("  Mode   : DRY RUN (no files written)")

    if not args.dry_run:
        if out_dir.exists():
            if args.clean:
                shutil.rmtree(out_dir)
            elif any(out_dir.iterdir()):
                if interactive:
                    ans = input(f"\nDestination '{out_dir}' is not empty. Clean and overwrite? [y/N]: ").strip().lower()
                    if ans != "y":
                        print("Aborted.")
                        return 1
                    shutil.rmtree(out_dir)
                else:
                    print(f"Error: destination '{out_dir}' already exists and is not empty. Pass --clean to overwrite.", file=sys.stderr)
                    return 1
        out_dir.mkdir(parents=True, exist_ok=True)

    total_files = 0
    manifest_dirs = []
    print("\nCopying directories:")
    for src_rel, dst_rel in dirs_to_copy:
        src = REPO_ROOT / src_rel
        if not src.exists():
            print(f"  [ERROR] Missing directory: {src}", file=sys.stderr)
            return 1
        cnt = copy_tree(src, out_dir / dst_rel, args.dry_run)
        total_files += cnt
        manifest_dirs.append(dst_rel)
        if src_rel == dst_rel:
            print(f"  + {dst_rel}/  ({cnt} files)")
        else:
            print(f"  + {src_rel}/ -> {dst_rel}/  ({cnt} files)")

    print("\nCopying files:")
    manifest_files = []
    for src_rel, dst_rel in files_to_copy:
        src = REPO_ROOT / src_rel
        cnt = copy_single_file(src, out_dir / dst_rel, args.dry_run)
        total_files += cnt
        manifest_files.append(dst_rel)
        if src_rel == dst_rel:
            print(f"  + {dst_rel}")
        else:
            print(f"  + {src_rel} -> {dst_rel}")

    renames = TARGETS[target].get("file_renames", {})
    if renames:
        print("\nStripping MCU prefixes from exported files:")
        for old_rel, new_rel in renames.items():
            print(f"  * {old_rel} -> {new_rel}")
            if not args.dry_run:
                old_p = out_dir / old_rel
                new_p = out_dir / new_rel
                if old_p.exists():
                    new_p.parent.mkdir(parents=True, exist_ok=True)
                    old_p.replace(new_p)

    if not args.dry_run:
        patch_exported_cmakelists(out_dir / "CMakeLists.txt", TARGETS[target]["cmake_port"], sbc)
        patches = TARGETS[target].get("text_patches", [])
        for p_rel in TARGETS[target].get("patch_files", []):
            p_path = out_dir / p_rel
            if p_path.exists():
                content = p_path.read_text(encoding="utf-8")
                for old_s, new_s in patches:
                    content = content.replace(old_s, new_s)
                p_path.write_text(content, encoding="utf-8")
        write_manifest(out_dir, target, sbc, manifest_dirs, manifest_files, with_tests)

    print(f"\nDone! Exported {total_files} files to: {out_dir}")
    print("\nNext step (build):")
    for line in TARGETS[target]["build_hint"].format(sbc=sbc).splitlines():
        print(f"  {line}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
