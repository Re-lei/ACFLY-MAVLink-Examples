<#
.SYNOPSIS
配置并增量编译 ACFly C++ 项目。

.PARAMETER Target
可选：仅编译指定目标（如 acfly_takeoff_land、acfly_square_flight、acfly_square_flight_yaw）。省略时编译全部目标。

.EXAMPLE
.\build.ps1

.EXAMPLE
.\build.ps1 -Target acfly_square_flight_yaw
#>
[CmdletBinding()]
param(
    [string]$Target
)

$ErrorActionPreference = 'Stop'
$cmake = Get-Command cmake.exe -CommandType Application -ErrorAction SilentlyContinue |
    Select-Object -First 1
if (-not $cmake) {
    throw '找不到 CMake。请安装 CMake 并将其添加到 PATH。'
}

$buildDir = Join-Path $PSScriptRoot 'build'
$configureArgs = @('-S', $PSScriptRoot, '-B', $buildDir)
if (-not (Test-Path -LiteralPath (Join-Path $buildDir 'CMakeCache.txt') -PathType Leaf)) {
    $configureArgs += @('-G', 'Ninja')
}

Write-Host '[1/2] 配置 CMake'
& $cmake.Source @configureArgs
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

$buildArgs = @('--build', $buildDir, '--parallel')
if ($Target) {
    $buildArgs += @('--target', $Target)
    Write-Host "[2/2] 编译 $Target"
} else {
    Write-Host '[2/2] 编译整个项目'
}

& $cmake.Source @buildArgs
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

Write-Host "编译完成。构建目录：$buildDir"
