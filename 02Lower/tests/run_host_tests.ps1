param(
    [string]$Gcc = 'C:\msys64\mingw64\bin\gcc.exe',
    [string]$Python = "$env:USERPROFILE\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe",
    [string]$Upper = (Join-Path (Split-Path (Split-Path (Split-Path $PSScriptRoot -Parent) -Parent) -Parent) 'upper'),
    [string]$Metrics = (Join-Path (Split-Path (Split-Path $PSScriptRoot -Parent) -Parent) 'logs/nav_upload_metrics.json'),
    [switch]$LegacyNav
)
$ErrorActionPreference = 'Stop'
$taskRoot = Split-Path $PSScriptRoot -Parent
if (-not (Test-Path -LiteralPath $Python -PathType Leaf)) {
    $Python = (Get-Command python3 -CommandType Application -ErrorAction Stop | Select-Object -First 1).Source
}
$taskBuild = Join-Path $PSScriptRoot '_build'
$taskPackages = Join-Path $Upper '_packages'
$taskOldPythonPath = $env:PYTHONPATH
$taskFixtures = Join-Path (Split-Path $taskRoot -Parent) 'verification/fixtures'
$taskOldCc = $env:CC
New-Item -ItemType Directory -Force -Path $taskBuild | Out-Null
Push-Location $taskRoot
$taskBuild = 'tests/_build' # GCC's Windows linker needs an ASCII output path.
try {
    if (Test-Path -LiteralPath $taskPackages -PathType Container) {
        $env:PYTHONPATH = (@($taskPackages, $taskOldPythonPath) | Where-Object { $_ }) -join [IO.Path]::PathSeparator
    }
    if (Test-Path -LiteralPath (Join-Path $taskFixtures 'rk/rk_protocol.py') -PathType Leaf) {
        $env:PYTHONPATH = (@($taskFixtures, $env:PYTHONPATH) | Where-Object { $_ }) -join [IO.Path]::PathSeparator
    }
    $env:CC = $Gcc
    function Invoke-TestCommand([string]$Exe, [string[]]$ArgsList) {
        & $Exe @ArgsList
        if ($LASTEXITCODE -ne 0) { throw "Test command failed ($LASTEXITCODE): $Exe" }
    }
    $taskCommon = @('-std=c11','-Wall','-Wextra','-Werror','-I','APP/include')
    Invoke-TestCommand $Gcc ($taskCommon + @('-I','tests/mocks_ops','tests/test_ops_link.c','APP/ops/ops_link.c','-lm','-o',"$taskBuild/test_ops_link.exe"))
    Invoke-TestCommand "$taskBuild/test_ops_link.exe" @()
    Invoke-TestCommand $Gcc ($taskCommon + @('tests/test_nav_yaw_control.c','APP/nav/nav_yaw_control.c','-lm','-o',"$taskBuild/test_nav_yaw_control.exe"))
    Invoke-TestCommand "$taskBuild/test_nav_yaw_control.exe" @()
    Invoke-TestCommand $Gcc ($taskCommon + @('tests/test_ops_segment.c','APP/nav/ops_segment.c','-lm','-o',"$taskBuild/test_ops_segment.exe"))
    Invoke-TestCommand "$taskBuild/test_ops_segment.exe" @()
    Invoke-TestCommand $Gcc ($taskCommon + @('-DTEST_RK_DMA_QUEUE','-O2','-shared','-I','tests/mocks_rk','tests/test_nav_board.c','APP/nav/nav_track.c','APP/nav/nav_yaw_control.c','APP/nav/ops_segment.c','APP/nav/segment_route.c','APP/rk/rk_rx.c','APP/rk/rk_protocol.c','-lm','-o',"$taskBuild/nav_board.dll"))
    Invoke-TestCommand $Python @('-B','tests/test_dual_uart.py',"$taskBuild/nav_board.dll")
    Invoke-TestCommand $Python @('-B','tests/test_segment_protocol.py',"$taskBuild/nav_board.dll")
    foreach ($device in @('motor','servo')) {
        $busTest = $taskCommon + @('-DTEST_BUS_DMA','-O2','-flto','-fwhole-program','-I','tests/mocks_rk','tests/test_bus_dma.c','-o',"$taskBuild/test_bus_$device.exe")
        if ($device -eq 'servo') { $busTest = @('-DTEST_SERVO_DMA') + $busTest }
        Invoke-TestCommand $Gcc $busTest
        Invoke-TestCommand "$taskBuild/test_bus_$device.exe" @()
    }
    Invoke-TestCommand $Python @('-B','tests/run_chassis_velocity_tests.py')
    Invoke-TestCommand $Gcc ($taskCommon + @('-DTEST_BUS_DMA','-O2','-flto','-fwhole-program','-I','tests/mocks_rk','tests/test_z_seek.c','APP/arm/arm_scurve.c','-lm','-o',"$taskBuild/test_z_seek.exe"))
    Invoke-TestCommand "$taskBuild/test_z_seek.exe" @()
    Invoke-TestCommand $Gcc ($taskCommon + @('-O2','-flto','-I','tests/mocks_rk','tests/test_chassis_control.c','-lm','-o',"$taskBuild/test_chassis_control.exe"))
    Invoke-TestCommand "$taskBuild/test_chassis_control.exe" @()
    if ($LegacyNav -and (Test-Path -LiteralPath (Join-Path $Upper 'src/upper_nav.py') -PathType Leaf)) {
        Invoke-TestCommand $Python @('-B','tests/test_nav_end_to_end.py',"$taskBuild/nav_board.dll",$Upper,$Metrics)
        Invoke-TestCommand $Python @('-B',(Join-Path $Upper 'src/upper_nav.py'),'--selftest')
    } else {
        Write-Output 'SKIP optional legacy nav_track/UpperNav integration (-LegacyNav).'
    }
    Write-Output 'PASS all single-route navigation host tests'
} finally {
    Pop-Location
    $env:PYTHONPATH = $taskOldPythonPath
    $env:CC = $taskOldCc
}
