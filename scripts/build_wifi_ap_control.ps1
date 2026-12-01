[CmdletBinding()]
param([string]$VcVarsPath, [string]$OutputDirectory=(Join-Path $env:LOCALAPPDATA 'Hexapod\wifi-ap-build'))
$ErrorActionPreference='Stop'
if (-not $VcVarsPath) {
    $vswhere=Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
    if (-not (Test-Path -LiteralPath $vswhere)) { throw 'Install Visual Studio C++ build tools, or specify -VcVarsPath.' }
    $installation=& $vswhere -latest -prerelease -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
    if (-not $installation) { throw 'No installed MSVC compiler found.' }
    $VcVarsPath=Join-Path $installation 'VC\Auxiliary\Build\vcvars64.bat'
}
if (-not (Test-Path -LiteralPath $VcVarsPath)) { throw 'vcvars64.bat not found.' }
$source=Join-Path $PSScriptRoot 'wifi_ap_control.cpp'
foreach ($path in @($VcVarsPath,$source,$OutputDirectory)) {
    if ($path -match '["\r\n%]') { throw 'Unsupported command-path character.' }
}
New-Item -ItemType Directory -Force -Path $OutputDirectory | Out-Null
$object=Join-Path $OutputDirectory 'wifi_ap_control.obj'
$binary=Join-Path $OutputDirectory 'wifi_ap_control.exe'
$command='call "'+$VcVarsPath+'" >nul && cl /nologo /std:c++17 /EHsc /W4 /WX /Fo"'+$object+'" /Fe"'+$binary+'" "'+$source+'" /link Wlanapi.lib Ole32.lib'
& cmd.exe /d /c $command
if ($LASTEXITCODE -ne 0) { throw 'Wi-Fi AP helper build failed.' }
$launcherSource=Join-Path $PSScriptRoot 'prepare_main_hub.ps1'
$launcherTarget=Join-Path $OutputDirectory 'prepare_main_hub.ps1'
if ([IO.Path]::GetFullPath($launcherSource) -ne [IO.Path]::GetFullPath($launcherTarget)) {
    Copy-Item -LiteralPath $launcherSource -Destination $launcherTarget -Force
}
& $binary --self-test
if ($LASTEXITCODE -ne 0) { throw 'Wi-Fi AP helper self-test failed.' }
Write-Output $binary
