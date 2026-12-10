param([string]$VisualStudioPath = '')
$ErrorActionPreference = 'Stop'
if (-not $VisualStudioPath) {
    $vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
    if (-not (Test-Path -LiteralPath $vswhere)) {
        throw 'Install Visual Studio C++ build tools, or supply -VisualStudioPath.'
    }
    $VisualStudioPath = (& $vswhere -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath | Select-Object -First 1)
}
$vcvars = Join-Path $VisualStudioPath 'VC\Auxiliary\Build\vcvars64.bat'
if (-not (Test-Path -LiteralPath $vcvars)) { throw 'vcvars64.bat not found.' }
$codeRoot = Split-Path -Parent $PSScriptRoot
$buildDir = Join-Path $PSScriptRoot '_build'
[void][System.IO.Directory]::CreateDirectory($buildDir)
$batchFile = Join-Path $buildDir 'run.cmd'
$logFile = Join-Path $buildDir 'results.log'
# Escape CMD percent expansion in generated literal paths. Every path is quoted.
function BatchPath([string]$value) { return $value.Replace('%', '%%') }
$batch = @(
    '@echo off',
    'chcp 65001 >nul',
    ('call "{0}" >nul' -f (BatchPath $vcvars)),
    'if errorlevel 1 exit /b %errorlevel%',
    ('cd /d "{0}"' -f (BatchPath $buildDir))
)
foreach ($encoderMode in 0, 1) {
    foreach ($asciiMode in 0, 1) {
        $exe = 'test_enc{0}_ascii{1}' -f $encoderMode, $asciiMode
        $batch += ('cl /nologo /TC /std:c11 /W4 /WX /Od /DOPS9_ENCODER_ENABLED={2} /DOPS9_TX_ASCII={3} /source-charset:.936 /execution-charset:utf-8 /I"{0}\mocks" /I"{1}\App" /I"{1}\Syetem\CRC" "{0}\test_app.c" /Fe{4}.exe /Fo{4}.obj' -f (BatchPath $PSScriptRoot), (BatchPath $codeRoot), $encoderMode, $asciiMode, $exe)
        $batch += 'if errorlevel 1 exit /b %errorlevel%'
        $batch += $exe + '.exe'
        $batch += 'if errorlevel 1 exit /b %errorlevel%'
    }
}
$batch += ('cl /nologo /TC /std:c11 /W4 /WX /Od /DOPS9_ENCODER_ENABLED=1 /DOPS9_TX_ASCII=1 /DOPS9_IMU_GYRO_TEMP_SLOPE_DPS_PER_C=0.02f /source-charset:.936 /execution-charset:utf-8 /I"{0}\mocks" /I"{1}\App" /I"{1}\Syetem\CRC" "{0}\test_app.c" /Fetest_temp_comp.exe /Fotest_temp_comp.obj' -f (BatchPath $PSScriptRoot), (BatchPath $codeRoot))
$batch += 'if errorlevel 1 exit /b %errorlevel%'
$batch += 'test_temp_comp.exe'
$batch += 'if errorlevel 1 exit /b %errorlevel%'
$batch += 'exit /b 0'
[System.IO.File]::WriteAllText($batchFile, ($batch -join "`r`n") + "`r`n", [System.Text.UTF8Encoding]::new($false))
& $env:ComSpec /d /c $batchFile 2>&1 | Tee-Object -FilePath $logFile
if ($LASTEXITCODE -ne 0) { throw "Host tests failed; see $logFile" }
