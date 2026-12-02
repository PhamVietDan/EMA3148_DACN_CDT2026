# Flashes build/Drone_H743.hex over ST-Link (SWD) with the STM32CubeProgrammer CLI bundled in STM32CubeIDE,
# verifies, then resets. Usage: .\tools\flash.ps1   (build first with .\tools\build.ps1)
# Only the program sectors are erased: the parameter sector (0x081E0000) is outside the hex and is kept.
$ide = if ($env:CUBEIDE_DIR) { $env:CUBEIDE_DIR } else { "D:\STM32CubeIDE_2.1.1\STM32CubeIDE" }
$cli = Get-ChildItem (Join-Path $ide "plugins") -Recurse -Filter STM32_Programmer_CLI.exe -ErrorAction SilentlyContinue |
       Select-Object -First 1 -ExpandProperty FullName
if (-not $cli) { Write-Error "Khong tim thay STM32_Programmer_CLI.exe trong $ide (dat CUBEIDE_DIR)"; exit 1 }
$hex = Join-Path (Split-Path $PSScriptRoot -Parent) "build\Drone_H743.hex"
if (-not (Test-Path $hex)) { Write-Error "Chua co $hex: chay .\tools\build.ps1 truoc"; exit 1 }
& $cli -c port=SWD mode=UR -w $hex -v -rst
exit $LASTEXITCODE
