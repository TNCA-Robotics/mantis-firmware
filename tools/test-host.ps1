param(
    [string]$Compiler = 'g++',
    [string]$ArduinoLibrariesPath = $env:ARDUINO_LIBRARIES_PATH,
    [switch]$Performance
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
if ([string]::IsNullOrWhiteSpace($ArduinoLibrariesPath)) {
    if ([string]::IsNullOrWhiteSpace($env:LOCALAPPDATA)) {
        throw 'Pass -ArduinoLibrariesPath or set ARDUINO_LIBRARIES_PATH.'
    }
    $ArduinoLibrariesPath = Join-Path $env:LOCALAPPDATA 'Arduino15/libraries'
}
$json = Join-Path $ArduinoLibrariesPath 'ArduinoJson/src'
if (!(Test-Path -LiteralPath $json -PathType Container)) {
    throw "ArduinoJson source not found at '$json'. Pass -ArduinoLibrariesPath or set ARDUINO_LIBRARIES_PATH."
}
$output = Join-Path $root 'build/host-tests'
New-Item -ItemType Directory -Path $output -Force | Out-Null

$sources = @(
    'firmware.cpp',
    'profile_config.cpp',
    'joint_servo_mapping.cpp',
    'motion_control.cpp',
    'servo_bus.cpp',
    'startup.cpp',
    'commands.cpp',
    'serial_io.cpp',
    'storage_tasks.cpp',
    'network.cpp'
) | ForEach-Object { Join-Path $root ('mantis-firmware/' + $_) }

$commonArguments = @(
    '-std=c++17',
    '-O1',
    '-g',
    '-Wall',
    '-Wextra',
    '-Werror',
    '-DARDUINOJSON_ENABLE_ARDUINO_STRING=0',
    '-DARDUINOJSON_ENABLE_ARDUINO_STREAM=0',
    '-DARDUINOJSON_ENABLE_PROGMEM=0',
    '-DARDUINOJSON_ENABLE_STD_STRING=1',
    '-I' + (Join-Path $root 'tests/host'),
    '-I' + (Join-Path $root 'mantis-firmware'),
    '-I' + $json
)
$stubs = Join-Path $root 'tests/host/network_display_stubs.cpp'

$regressionExecutable = Join-Path $output 'regression.exe'
$regressionArguments = $commonArguments + $sources + @(
    $stubs,
    (Join-Path $root 'tests/host/regression.cpp'),
    '-o',
    $regressionExecutable
)
& $Compiler @regressionArguments
if ($LASTEXITCODE -ne 0) { throw 'Host compilation failed' }

Push-Location $root
try {
    & $regressionExecutable
    if ($LASTEXITCODE -ne 0) { throw 'Host tests failed' }

    & node (Join-Path $root 'tests/web_page_test.cjs')
    if ($LASTEXITCODE -ne 0) { throw 'Web tests failed' }

    if ($Performance) {
        $performanceExecutable = Join-Path $output 'performance.exe'
        $performanceArguments = $commonArguments + $sources + @(
            $stubs,
            (Join-Path $root 'tests/host/performance.cpp'),
            '-o',
            $performanceExecutable
        )
        & $Compiler @performanceArguments
        if ($LASTEXITCODE -ne 0) { throw 'Host performance compilation failed' }

        & $performanceExecutable
        if ($LASTEXITCODE -ne 0) { throw 'Host performance test failed' }
    }
} finally {
    Pop-Location
}
