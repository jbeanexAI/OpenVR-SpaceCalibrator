<#
.SYNOPSIS
Shows which Space Calibrator SteamVR drivers are registered, and switches between Steam's and the jb-lock one.

.DESCRIPTION
SteamVR must only ever load one Space Calibrator driver. Without -Use this only reports; it changes nothing.
-Use jb registers the jb-lock driver next to this script and unregisters every other Space Calibrator driver;
-Use steam does the reverse. Both refuse to run while SteamVR is running, back up openvrpaths.vrpath first and use
SteamVR's own vrpathreg.

.EXAMPLE
powershell -ExecutionPolicy Bypass -File .\spacecal-driver.ps1
powershell -ExecutionPolicy Bypass -File .\spacecal-driver.ps1 -Use jb
powershell -ExecutionPolicy Bypass -File .\spacecal-driver.ps1 -Use steam
#>
param(
    [ValidateSet("jb", "steam")] [string] $Use,
    [string] $JbDriver = [IO.Path]::Combine($PSScriptRoot, "driver", "01spacecalibrator"),
    [string] $SteamDriver = "C:\Program Files (x86)\Steam\steamapps\common\01spacecalibrator",
    [string] $OpenVRPaths = [IO.Path]::Combine("$env:LOCALAPPDATA", "openvr", "openvrpaths.vrpath")
)
$ErrorActionPreference = "Stop"
$DriverName = "01spacecalibrator"

function Normalize([string] $path) {
    [IO.Path]::GetFullPath($path).TrimEnd('\', '/')
}

function Same([string] $a, [string] $b) {
    (Normalize $a) -ieq (Normalize $b)
}

function Get-ManifestName([string] $dir) {
    $manifest = [IO.Path]::Combine($dir, "driver.vrdrivermanifest")
    if (-not (Test-Path -LiteralPath $manifest)) { return $null }
    try { (Get-Content -LiteralPath $manifest -Raw | ConvertFrom-Json).name } catch { $null }
}

function Get-Flavor([string] $dir) {
    $dll = [IO.Path]::Combine($dir, "bin", "win64", "driver_$DriverName.dll")
    if (-not (Test-Path -LiteralPath $dll)) { return "no driver DLL" }
    $text = [Text.Encoding]::ASCII.GetString([IO.File]::ReadAllBytes($dll))
    if ($text.Contains("+ jb-lock")) { return "jb-lock" }
    if (Same $dir $SteamDriver) { return "Steam's" }
    return "other"
}

function Get-State {
    $paths = Get-Content -LiteralPath $OpenVRPaths -Raw | ConvertFrom-Json
    $runtime = @($paths.runtime) | Select-Object -First 1
    $drivers = @()
    foreach ($dir in @($paths.external_drivers)) {
        if ($dir -and (Get-ManifestName $dir) -eq $DriverName) {
            $drivers += [pscustomobject]@{ Path = $dir; Where = "external"; Flavor = Get-Flavor $dir }
        }
    }
    if ($runtime) {
        $builtin = [IO.Path]::Combine($runtime, "drivers")
        foreach ($dir in Get-ChildItem -LiteralPath $builtin -Directory -ErrorAction SilentlyContinue) {
            if ((Get-ManifestName $dir.FullName) -eq $DriverName) {
                $drivers += [pscustomobject]@{ Path = $dir.FullName; Where = "SteamVR drivers folder"; Flavor = Get-Flavor $dir.FullName }
            }
        }
    }
    [pscustomobject]@{ Runtime = $runtime; Drivers = $drivers }
}

function Show-State($state) {
    Write-Host "Space Calibrator drivers SteamVR will find:"
    if ($state.Drivers.Count -eq 0) { Write-Host "  none" }
    foreach ($d in $state.Drivers) { Write-Host ("  {0,-8} {1}  ({2})" -f $d.Flavor, $d.Path, $d.Where) }
    if ($state.Drivers.Count -gt 1) {
        Write-Warning "More than one Space Calibrator driver is registered. Run this script with -Use jb or -Use steam while SteamVR is closed."
    }
}

function Invoke-VrPathReg($runtime, [string[]] $arguments) {
    $tool = [IO.Path]::Combine($runtime, "bin", "win64", "vrpathreg.exe")
    if (-not (Test-Path -LiteralPath $tool)) { throw "vrpathreg not found at $tool" }
    & $tool @arguments
    if ($LASTEXITCODE -ne 0) { Write-Warning "vrpathreg $($arguments -join ' ') exited with $LASTEXITCODE" }
}

$state = Get-State
Show-State $state
if (-not $Use) { exit 0 }

$running = Get-Process -Name vrserver, vrmonitor, vrcompositor, vrstartup -ErrorAction SilentlyContinue
if ($running) { throw "SteamVR is running ($(@($running.Name) -join ', ')). Quit SteamVR first." }

$keep = if ($Use -eq "jb") { $JbDriver } else { $SteamDriver }
if ((Get-ManifestName $keep) -ne $DriverName) { throw "No Space Calibrator driver at $keep" }
if ($Use -eq "jb" -and (Get-Flavor $keep) -ne "jb-lock") { throw "$keep doesn't contain the jb-lock driver" }

$builtin = @($state.Drivers | Where-Object { $_.Where -ne "external" -and -not (Same $_.Path $keep) })
if ($builtin.Count -gt 0) {
    throw "A Space Calibrator driver sits in SteamVR's own drivers folder ($($builtin[0].Path)); move it out of SteamVR first."
}

$backup = "$OpenVRPaths.bak-$(Get-Date -Format yyyyMMdd-HHmmss)"
Copy-Item -LiteralPath $OpenVRPaths -Destination $backup
Write-Host "Backed up $OpenVRPaths to $backup"

foreach ($d in $state.Drivers) {
    if (-not (Same $d.Path $keep)) {
        Write-Host "Unregistering $($d.Path)"
        Invoke-VrPathReg $state.Runtime @("removedriver", $d.Path)
    }
}
if (-not ($state.Drivers | Where-Object { Same $_.Path $keep })) {
    Write-Host "Registering $keep"
    Invoke-VrPathReg $state.Runtime @("adddriver", (Normalize $keep))
}

$after = Get-State
Show-State $after
if ($after.Drivers.Count -ne 1 -or -not (Same $after.Drivers[0].Path $keep)) {
    throw "Registration didn't end up with exactly $keep; restore $backup if needed."
}
Write-Host "Done: SteamVR will load the $($after.Drivers[0].Flavor) driver from $keep."
