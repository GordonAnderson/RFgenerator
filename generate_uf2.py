import os
import re
import shutil
Import("env")

# Matches the `Version` string in src/RFgenerator.cpp, e.g.
#   const char   Version[] PROGMEM = "MIPS RF Generator Version 1.11, Dec 5, 2026";
# -> "1.11". Reading it out of the source rather than duplicating a version
# number here means firmware/'s filename always matches what the GVER
# command reports on the device.
VERSION_RE = re.compile(r'Version\[\]\s*PROGMEM\s*=\s*"[^"]*Version\s+([0-9]+\.[0-9]+)', re.IGNORECASE)

# Hardware variant defines from platformio.ini build_flags. Any that are
# enabled get appended to the firmware/ filename so variant builds don't
# overwrite (or get confused with) the standard build.
VARIANT_DEFINES = ("RFGEN2", "SINGLEENDED", "TRIGINVERTED", "QUENCH")

def get_firmware_version(project_dir):
    src = os.path.join(project_dir, "src", "RFgenerator.cpp")
    try:
        with open(src, "r") as f:
            contents = f.read()
    except OSError:
        return None
    match = VERSION_RE.search(contents)
    return match.group(1) if match else None

def get_variant_suffix(env):
    defines = set()
    for d in env.get("CPPDEFINES", []):
        defines.add(d[0] if isinstance(d, (list, tuple)) else str(d))
    return "".join(f"-{d}" for d in VARIANT_DEFINES if d in defines)

def convert_to_uf2(source, target, env):
    project_dir = env["PROJECT_DIR"]

    # Get the concrete path strings
    bin_file = str(target[0])
    uf2_file = bin_file.replace(".bin", ".uf2")

    print("\n==================================================")
    print(f"UF2 SCRIPT TRIGGERED!")
    print(f"Source Binary: {bin_file}")
    print(f"Target UF2:    {uf2_file}")
    print("==================================================\n")

    # Run the tool explicitly with python3.
    # Base address must match the board's flash_with_bootloader.ld FLASH
    # origin (0x4000 = first 16KB reserved for the UF2 bootloader on the
    # itsybitsy_m4/SAMD51). Writing at 0x0000 instead puts the app image
    # over the bootloader's own region, so the vector table the bootloader
    # looks for at 0x4000 is never there and it never jumps to the app.
    uf2conv = os.path.join(project_dir, "uf2conv.py")
    cmd = f'python3 "{uf2conv}" -b 0x4000 -c -o "{uf2_file}" "{bin_file}"'
    env.Execute(cmd)

    # Also drop versioned copies into firmware/ at the project root, named
    # from the Version string embedded in src/RFgenerator.cpp (e.g.
    # RFgenerator-v1.11.uf2, RFgenerator-v1.11-RFGEN2.uf2). Rebuilding at the
    # same version overwrites those same files until the version bumps.
    version = get_firmware_version(project_dir)
    if not version:
        print("UF2 SCRIPT: could not find a Version string in src/RFgenerator.cpp - skipping firmware/ copy\n")
        return

    name = f"RFgenerator-v{version}{get_variant_suffix(env)}"
    firmware_dir = os.path.join(project_dir, "firmware")
    os.makedirs(firmware_dir, exist_ok=True)
    for src_file, ext in ((uf2_file, "uf2"), (bin_file, "bin")):
        versioned_path = os.path.join(firmware_dir, f"{name}.{ext}")
        shutil.copyfile(src_file, versioned_path)
        print(f"UF2 SCRIPT: copied to {versioned_path}")
    print("")

# Print immediately when PlatformIO parses the ini file to confirm it's loaded
print("\n---> UF2 Extra Script Loaded successfully into PlatformIO Build Pipeline <---\n")

# Use a broader build target hook to guarantee it intercepts the binary creation
env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", convert_to_uf2)
