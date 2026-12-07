# Builds the camera board's firmware: MicroPython + camera API + tagdet (AprilTag detector).
# Sources live in C:\esp\touchgo (see ../README.md, "Rebuilding the firmware").
param([string]$Src = "C:/esp/touchgo", [string]$Idf = "C:/esp/v5.5.2/esp-idf", [string]$Tools = "C:/Espressif/tools")
$fw = $PSScriptRoot.Replace([char]92, [char]47)
$py = "$Tools/python/v5.5.2/venv/Scripts"
$env:IDF_PATH = $Idf
$env:IDF_TOOLS_PATH = $Tools
$env:IDF_PYTHON_ENV_PATH = "$Tools/python/v5.5.2/venv"
$env:ESP_ROM_ELF_DIR = "$Tools/esp-rom-elfs/20241011"
$env:ESP_IDF_VERSION = "5.5"
$env:MICROPY_MPYCROSS = "$Src/mpycross/mpy_cross/mpy-cross.exe"
$env:PATH = (@(
    $py,
    "$Tools/cmake/3.30.2/cmake-3.30.2-windows-x86_64/bin",
    "$Tools/ninja/1.12.1",
    "$Tools/xtensa-esp-elf/esp-14.2.0_20251107/xtensa-esp-elf/bin",
    "$Tools/riscv32-esp-elf/esp-14.2.0_20251107/riscv32-esp-elf/bin",
    "$Tools/esp32ulp-elf/2.38_20240113/esp32ulp-elf/bin",
    "C:/Program Files/Git/cmd", "C:/Program Files/Git/usr/bin",
    "C:/Windows/System32", "C:/Windows"
) -join ";").Replace([char]47, [char]92)
Remove-Item Env:MSYSTEM -ErrorAction SilentlyContinue
Set-Location "$Src/micropython/ports/esp32"
& "$py/python.exe" "$Idf/tools/idf.py" -B "$Src/build" `
    -D MICROPY_BOARD=TOUCHGO_CAM -D "MICROPY_BOARD_DIR=$fw/board" -D "USER_C_MODULES=$fw/modules.cmake" `
    -D "CAMERA_API_DIR=$Src/micropython-camera-API" -D "APRILTAG_DIR=$Src/apriltag" `
    -D "EXTRA_COMPONENT_DIRS=$Src/micropython-camera-API" build
exit $LASTEXITCODE
