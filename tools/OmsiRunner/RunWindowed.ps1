[CmdletBinding()]
param(
    [string]$OmsiRoot = $env:OPENBUS_OMSI_ROOT,
    [Parameter(Mandatory = $true)]
    [string]$CaptureDirectory,
    [ValidateSet('net5.0-windows', 'net6.0-windows')]
    [string]$Framework = 'net6.0-windows',
    [ValidateRange(1, 4096)]
    [int]$ClientWidth = 960,
    [ValidateRange(1, 2160)]
    [int]$ClientHeight = 640,
    [switch]$EnableWindowDispatch,
    [switch]$PreflightOnly
)

$ErrorActionPreference = 'Stop'
if ([string]::IsNullOrWhiteSpace($OmsiRoot)) {
    $OmsiRoot = 'C:\Program Files (x86)\Steam\steamapps\common\OMSI 2'
}
$OmsiRoot = [System.IO.Path]::GetFullPath($OmsiRoot)
$CaptureDirectory = [System.IO.Path]::GetFullPath($CaptureDirectory)
$manifestPath = "$CaptureDirectory.plugin-recovery.json"
$plugins = Join-Path $OmsiRoot 'Plugins'
$pluginLog = Join-Path $OmsiRoot 'omsiHookRPCPluginLog.txt'
$source = Join-Path $PSScriptRoot "NativePlugin\bin\x86\Release\$Framework"
$names = @('OmsiHookRPCPlugin.dll', 'OmsiHookRPCPluginNE.dll',
    'OmsiHookRPCPlugin.deps.json', 'OmsiHookRPCPlugin.runtimeconfig.json',
    'OmsiHookRPCPlugin.opl', 'OpenBusOmsiHookInvoker.dll', 'OpenBusNativeInvoker.dll')

if (Get-Process -Name Omsi -ErrorAction SilentlyContinue) { throw 'Close OMSI before starting the temporary plugin session.' }
if (-not (Test-Path -LiteralPath $plugins -PathType Container)) { throw "OMSI plugin directory not found: $plugins" }
if (Test-Path -LiteralPath $CaptureDirectory) { throw "Capture directory already exists: $CaptureDirectory" }
if (Test-Path -LiteralPath $pluginLog) { throw "Existing RPC plugin log must not be overwritten: $pluginLog" }

$files = foreach ($name in $names) {
    $from = Join-Path $source $name
    $to = Join-Path $plugins $name
    if (-not (Test-Path -LiteralPath $from -PathType Leaf)) { throw "Build the native plugin first; missing $from" }
    if (Test-Path -LiteralPath $to) { throw "Existing plugin file must not be overwritten: $to" }
    [pscustomobject]@{ source = $from; destination = $to; sha256 = (Get-FileHash -LiteralPath $from -Algorithm SHA256).Hash }
}
$manifest = [pscustomobject]@{
    omsi_root = $OmsiRoot
    capture_directory = $CaptureDirectory
    plugin_log = $pluginLog
    files = @($files | Select-Object destination, sha256)
}
$manifestBytes = [System.Text.Encoding]::UTF8.GetBytes(($manifest | ConvertTo-Json -Depth 5))
$manifestStream = [System.IO.File]::Open($manifestPath, [System.IO.FileMode]::CreateNew)
try { $manifestStream.Write($manifestBytes, 0, $manifestBytes.Length) } finally { $manifestStream.Dispose() }

$created = @{}
$clean = $true
try {
    foreach ($file in $files) {
        $bytes = [System.IO.File]::ReadAllBytes($file.source)
        if ((Get-FileHash -LiteralPath $file.source -Algorithm SHA256).Hash -ne $file.sha256) {
            throw "Plugin source changed during deployment: $($file.source)"
        }
        $stream = [System.IO.File]::Open($file.destination, [System.IO.FileMode]::CreateNew)
        $created[$file.destination] = $file.sha256
        try { $stream.Write($bytes, 0, $bytes.Length) } finally { $stream.Dispose() }
    }
    $previousDispatch = [Environment]::GetEnvironmentVariable('OPENBUS_OMSI_RPC_WINDOW_DISPATCH', 'Process')
    try {
        if ($EnableWindowDispatch) {
            [Environment]::SetEnvironmentVariable('OPENBUS_OMSI_RPC_WINDOW_DISPATCH', '1', 'Process')
        }
        & (Join-Path $PSScriptRoot '..\OmsiWindowedValidation.ps1') `
            -OmsiRoot $OmsiRoot -CaptureDirectory $CaptureDirectory `
            -ClientWidth $ClientWidth -ClientHeight $ClientHeight -PreflightOnly:$PreflightOnly
    } finally {
        [Environment]::SetEnvironmentVariable('OPENBUS_OMSI_RPC_WINDOW_DISPATCH', $previousDispatch, 'Process')
    }
} finally {
    $cleanupDeadline = [DateTime]::UtcNow.AddSeconds(3)
    do {
        $running = @(Get-Process -Name Omsi -ErrorAction SilentlyContinue)
        if ($running.Count -eq 0) { break }
        Start-Sleep -Milliseconds 200
    } while ([DateTime]::UtcNow -lt $cleanupDeadline)
    if ($running.Count -ne 0) {
        $clean = $false
        Write-Warning 'OMSI remains running; temporary plugin files were retained.'
    } else {
        foreach ($path in $created.Keys) {
            if (Test-Path -LiteralPath $path) {
                if ((Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash -ne $created[$path]) {
                    $clean = $false
                    Write-Warning "Retaining modified or partially written plugin file: $path"
                } else {
                    Remove-Item -LiteralPath $path
                }
            }
        }
        if (Test-Path -LiteralPath $pluginLog) {
            $content = Get-Content -LiteralPath $pluginLog -Raw
            $destination = Join-Path $CaptureDirectory 'omsi-rpc-plugin.log'
            if ($content -match 'Omsi Hook RPC Plugin' -and
                (Test-Path -LiteralPath $CaptureDirectory -PathType Container) -and
                -not (Test-Path -LiteralPath $destination)) {
                Move-Item -LiteralPath $pluginLog -Destination $destination
            } else {
                $clean = $false
                Write-Warning "Retaining unrecognized or conflicting plugin log: $pluginLog"
            }
        }
    }
    if ($clean) {
        Remove-Item -LiteralPath $manifestPath
    } else {
        Write-Warning "Review the retained recovery inventory before manual cleanup: $manifestPath"
    }
}
