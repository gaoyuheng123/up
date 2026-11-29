param([string]$Compiler = 'gcc')
$ErrorActionPreference = 'Stop'
$projectRoot = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$compilerPath = (Get-Command $Compiler -ErrorAction Stop).Source
$env:PATH = (Split-Path $compilerPath) + ';' + $env:PATH
$outputDir = Join-Path $projectRoot 'build/host-control'
New-Item -ItemType Directory -Force -Path $outputDir | Out-Null
$folders = @('tests/control/stubs','application','application/chassis','application/typedef',
    'application/other','application/IMU','application/gimbal','application/robot_cmd',
    'application/shoot','application/app_test','application/communication',
    'bsp/boards','components/controller','components/support')
$includes = $folders | ForEach-Object { '-I' + (Join-Path $projectRoot $_) }
$exe = Join-Path $outputDir 'chassis-reconnect.exe'
& $Compiler -std=c11 -O2 -fwhole-program -ffunction-sections -fdata-sections '-Wl,--gc-sections' `
    -Wall -Wextra -Werror -DROBOT_BOARD_ROLE=0 @includes `
    (Join-Path $PSScriptRoot 'test_chassis_reconnect.c') -lm -o $exe
if ($LASTEXITCODE -ne 0) { throw 'Chassis reconnect harness compile failed' }
& $exe
if ($LASTEXITCODE -ne 0) { throw 'Chassis reconnect tests failed' }
$yawExe = Join-Path $outputDir 'big-yaw-reconnect.exe'
& $Compiler -std=c11 -O2 -fwhole-program -ffunction-sections -fdata-sections '-Wl,--gc-sections' `
    -Wall -Wextra -Werror -DROBOT_BOARD_ROLE=0 @includes `
    (Join-Path $PSScriptRoot 'test_big_yaw_reconnect.c') -lm -o $yawExe
if ($LASTEXITCODE -ne 0) { throw 'Big yaw reconnect harness compile failed' }
& $yawExe
if ($LASTEXITCODE -ne 0) { throw 'Big yaw reconnect tests failed' }
$upperExe = Join-Path $outputDir 'upper-reconnect.exe'
& $Compiler -std=c11 -O2 -fwhole-program -ffunction-sections -fdata-sections '-Wl,--gc-sections' `
    -Wall -Wextra -Werror -DROBOT_BOARD_ROLE=1 -DPC_LINK_ENABLE=1 @includes `
    (Join-Path $PSScriptRoot 'test_upper_reconnect.c') -lm -o $upperExe
if ($LASTEXITCODE -ne 0) { throw 'Upper reconnect harness compile failed' }
& $upperExe
if ($LASTEXITCODE -ne 0) { throw 'Upper reconnect tests failed' }
$pitchExe = Join-Path $outputDir 'pitch-reconnect.exe'
& $Compiler -std=c11 -O2 -fwhole-program -ffunction-sections -fdata-sections '-Wl,--gc-sections' `
    -Wall -Wextra -Werror -DROBOT_BOARD_ROLE=1 -DPC_LINK_ENABLE=0 @includes `
    (Join-Path $PSScriptRoot 'test_pitch_reconnect.c') -lm -o $pitchExe
if ($LASTEXITCODE -ne 0) { throw 'Pitch reconnect harness compile failed' }
& $pitchExe
if ($LASTEXITCODE -ne 0) { throw 'Pitch reconnect tests failed' }
$shootExe = Join-Path $outputDir 'shoot-link.exe'
& $Compiler -std=c11 -O2 -fwhole-program -ffunction-sections -fdata-sections '-Wl,--gc-sections' `
    -Wall -Wextra -Werror -DROBOT_BOARD_ROLE=1 -DPC_LINK_ENABLE=0 @includes `
    (Join-Path $PSScriptRoot 'test_shoot_link.c') -lm -o $shootExe
if ($LASTEXITCODE -ne 0) { throw 'Shooter link harness compile failed' }
& $shootExe
if ($LASTEXITCODE -ne 0) { throw 'Shooter link tests failed' }
