param([string]$Compiler = 'gcc')

$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
Push-Location $projectRoot
try {
    $includes = @('-IInc')
    foreach ($dir in @('Drivers', 'Middlewares', 'bsp', 'modules', 'application', 'Inc')) {
        $includes += '-I' + $dir
        $includes += Get-ChildItem $dir -Directory -Recurse | ForEach-Object { '-I' + $_.FullName }
    }
    New-Item build -ItemType Directory -Force | Out-Null
    # Use the real firmware types; unused CMSIS ARM intrinsics are never executed.
    # The cast warnings belong to CMSIS's 32-bit MMIO addresses on a 64-bit host.
    foreach ($testName in @('shoot_jam_test', 'shoot_cmd_test', 'shoot_interlock_test')) {
        $heatModes = @(0, 1)
        foreach ($heatMode in $heatModes) {
            & $Compiler -std=gnu11 -DUSE_HAL_DRIVER -DSTM32F407xx -DARM_MATH_CM4 `
                -D__ARM_FEATURE_DSP=1 "-DSHOOT_HEAT_LIMIT_ENABLE=$heatMode" `
                -Wall -Wextra -Werror -Wno-pointer-to-int-cast -Wno-int-to-pointer-cast `
                @includes "tests/$testName.c" -o "build/$testName.exe"
            if ($LASTEXITCODE -ne 0) { throw "$testName compilation failed." }
            & "./build/$testName.exe"
            if ($LASTEXITCODE -ne 0) { throw "$testName failed." }
        }
    }
}
finally {
    Pop-Location
}
