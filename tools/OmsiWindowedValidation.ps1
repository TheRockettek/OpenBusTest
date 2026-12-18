[CmdletBinding()]
param(
    [string]$OmsiRoot = $env:OPENBUS_OMSI_ROOT,
    [string]$CaptureDirectory,
    [ValidateRange(1, 600)]
    [int]$StartupTimeoutSeconds = 120,
    [ValidateRange(800, 4096)]
    [int]$WindowWidth = 1280,
    [ValidateRange(600, 2160)]
    [int]$WindowHeight = 800,
    [ValidateRange(1, 4096)]
    [int]$ClientWidth,
    [ValidateRange(1, 2160)]
    [int]$ClientHeight,
    [string]$MapName,
    [string]$SpawnName,
    [ValidateRange(10, 600)]
    [int]$MapLoadTimeoutSeconds = 180,
    [ValidateRange(1, 120)]
    [int]$ForegroundTimeoutSeconds = 30,
    [switch]$AllowBackgroundWindowMessages,
    [switch]$AllowPersistentChanges,
    [switch]$PreflightOnly
)

$ErrorActionPreference = 'Stop'

if ($PSBoundParameters.ContainsKey('MapName') -ne $PSBoundParameters.ContainsKey('SpawnName')) {
    throw 'MapName and SpawnName must be specified together.'
}
if ($PSBoundParameters.ContainsKey('MapName') -and
    ([string]::IsNullOrWhiteSpace($MapName) -or [string]::IsNullOrWhiteSpace($SpawnName))) {
    throw 'MapName and SpawnName must not be empty.'
}
if ($PSBoundParameters.ContainsKey('MapName') -ne $AllowPersistentChanges.IsPresent) {
    throw 'Map loading requires MapName, SpawnName, and explicit -AllowPersistentChanges consent.'
}
if ($AllowBackgroundWindowMessages -and -not $PSBoundParameters.ContainsKey('MapName')) {
    throw 'AllowBackgroundWindowMessages requires map loading.'
}
if ($PreflightOnly -and $PSBoundParameters.ContainsKey('MapName')) {
    throw 'PreflightOnly cannot be combined with map loading.'
}
if ($PSBoundParameters.ContainsKey('ClientWidth') -ne $PSBoundParameters.ContainsKey('ClientHeight')) {
    throw 'ClientWidth and ClientHeight must be specified together.'
}
if ($PSBoundParameters.ContainsKey('ClientWidth') -and
    ($PSBoundParameters.ContainsKey('WindowWidth') -or $PSBoundParameters.ContainsKey('WindowHeight'))) {
    throw 'Specify either ClientWidth/ClientHeight or WindowWidth/WindowHeight, not both.'
}

if ([string]::IsNullOrWhiteSpace($OmsiRoot)) {
    $OmsiRoot = 'C:\Program Files (x86)\Steam\steamapps\common\OMSI 2'
}
$OmsiRoot = [System.IO.Path]::GetFullPath($OmsiRoot)
$OmsiExecutable = Join-Path $OmsiRoot 'Omsi.exe'
$OptionsPath = Join-Path $OmsiRoot 'options.cfg'
$LogPath = Join-Path $OmsiRoot 'logfile.txt'
$LastStationPath = Join-Path $OmsiRoot 'laststn.osn'
$AutoLastStationPath = Join-Path $OmsiRoot 'alaststn.osn'

if (-not (Test-Path -LiteralPath $OmsiExecutable -PathType Leaf)) {
    throw "OMSI executable not found: $OmsiExecutable"
}
if (-not (Test-Path -LiteralPath $OptionsPath -PathType Leaf)) {
    throw "OMSI options file not found: $OptionsPath"
}
if (Get-Process -Name Omsi -ErrorAction SilentlyContinue) {
    throw 'Another OMSI process is already running; refusing to attach or alter its window.'
}

if ([string]::IsNullOrWhiteSpace($CaptureDirectory)) {
    $stamp = [DateTime]::UtcNow.ToString('yyyyMMddTHHmmssZ')
    $CaptureDirectory = Join-Path $PSScriptRoot "..\captures\OB-OMSI-WINDOWED-$stamp"
}
$CaptureDirectory = [System.IO.Path]::GetFullPath($CaptureDirectory)
if (Test-Path -LiteralPath $CaptureDirectory) {
    throw "Capture directory already exists: $CaptureDirectory"
}
New-Item -ItemType Directory -Path $CaptureDirectory | Out-Null

if (-not ('OpenBusOmsiWindow' -as [type])) {
    Add-Type -TypeDefinition @'
using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using System.Text;

public static class OpenBusOmsiWindow {
    public sealed class WindowInfo {
        public IntPtr Handle;
        public int ProcessId;
        public string Title;
        public string ClassName;
        public int X;
        public int Y;
        public int Width;
        public int Height;
        public int ClientX;
        public int ClientY;
        public int ClientWidth;
        public int ClientHeight;
        public bool Visible;
        public bool Zoomed;
    }

    public delegate bool EnumWindowsProc(IntPtr handle, IntPtr parameter);

    [DllImport("user32.dll")]
    private static extern bool EnumWindows(EnumWindowsProc callback, IntPtr parameter);
    [DllImport("user32.dll")]
    private static extern uint GetWindowThreadProcessId(IntPtr handle, out int processId);
    [DllImport("user32.dll", CharSet = CharSet.Unicode)]
    private static extern int GetWindowText(IntPtr handle, StringBuilder text, int maxCount);
    [DllImport("user32.dll", CharSet = CharSet.Unicode)]
    private static extern int GetClassName(IntPtr handle, StringBuilder className, int maxCount);
    [DllImport("user32.dll")]
    private static extern bool GetWindowRect(IntPtr handle, out Rect rect);
    [DllImport("user32.dll")]
    private static extern bool GetClientRect(IntPtr handle, out Rect rect);
    [DllImport("user32.dll")]
    private static extern bool ClientToScreen(IntPtr handle, ref Point point);
    [DllImport("user32.dll")]
    private static extern bool IsWindowVisible(IntPtr handle);
    [DllImport("user32.dll")]
    private static extern bool IsZoomed(IntPtr handle);
    [DllImport("user32.dll")]
    public static extern bool ShowWindow(IntPtr handle, int command);
    [DllImport("user32.dll", SetLastError = true)]
    public static extern bool SetWindowPos(IntPtr handle, IntPtr insertAfter,
        int x, int y, int width, int height, uint flags);
    [DllImport("user32.dll")]
    public static extern IntPtr GetForegroundWindow();
    [DllImport("user32.dll")]
    public static extern int GetSystemMetrics(int index);

    [StructLayout(LayoutKind.Sequential)]
    private struct Rect {
        public int Left;
        public int Top;
        public int Right;
        public int Bottom;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct Point {
        public int X;
        public int Y;
    }

    public static List<WindowInfo> ForProcess(int targetProcessId) {
        var result = new List<WindowInfo>();
        EnumWindows((handle, parameter) => {
            int processId;
            GetWindowThreadProcessId(handle, out processId);
            if (processId == targetProcessId) {
                var title = new StringBuilder(512);
                var className = new StringBuilder(256);
                Rect rect;
                Rect client;
                var clientOrigin = new Point();
                if (!GetWindowRect(handle, out rect) ||
                    !GetClientRect(handle, out client) ||
                    !ClientToScreen(handle, ref clientOrigin))
                    return true;
                result.Add(new WindowInfo {
                    Handle = handle,
                    ProcessId = processId,
                    Title = GetWindowText(handle, title, title.Capacity) > 0
                        ? title.ToString()
                        : "",
                    ClassName = GetClassName(handle, className, className.Capacity) > 0
                        ? className.ToString()
                        : "",
                    X = rect.Left,
                    Y = rect.Top,
                    Width = rect.Right - rect.Left,
                    Height = rect.Bottom - rect.Top,
                    ClientX = clientOrigin.X,
                    ClientY = clientOrigin.Y,
                    ClientWidth = client.Right - client.Left,
                    ClientHeight = client.Bottom - client.Top,
                    Visible = IsWindowVisible(handle),
                    Zoomed = IsZoomed(handle)
                });
            }
            return true;
        }, IntPtr.Zero);
        return result;
    }
}
'@
}

$backupDirectory = Join-Path ([System.IO.Path]::GetTempPath()) (
    'OpenBusOmsiValidation-' + [Guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $backupDirectory | Out-Null
$originalFiles = @{}
$restorePaths = @($OptionsPath, $LogPath)
if ($PSBoundParameters.ContainsKey('MapName')) {
    $restorePaths += @($LastStationPath, $AutoLastStationPath)
}
$process = $null
$mainWindow = $null
$runError = $null
$settingsRestored = $false
$screenshotCount = 0
$lastScreenshotUtc = $null
$manifest = $null
$screenshotPath = Join-Path $CaptureDirectory 'omsi-current.png'

try {
    foreach ($path in $restorePaths) {
        $exists = Test-Path -LiteralPath $path -PathType Leaf
        $original = [ordered]@{
            exists = $exists
            bytes = $null
            lastWriteTimeUtc = $null
            attributes = $null
            backupPath = $null
        }
        if ($exists) {
            $item = Get-Item -LiteralPath $path
            $original.bytes = [System.IO.File]::ReadAllBytes($path)
            $original.lastWriteTimeUtc = $item.LastWriteTimeUtc
            $original.attributes = [uint32][int]$item.Attributes
            $original.backupPath = Join-Path $backupDirectory $item.Name
            [System.IO.File]::WriteAllBytes($original.backupPath, $original.bytes)
        }
        $originalFiles[$path] = [pscustomobject]$original
    }
    $backupManifest = foreach ($path in $restorePaths) {
        $original = $originalFiles[$path]
        [pscustomobject]@{
            path = $path
            exists = $original.exists
            last_write_time_utc = if ($original.exists) {
                $original.lastWriteTimeUtc.ToString('o')
            } else {
                $null
            }
            attributes = if ($original.exists) {
                [uint32]$original.attributes
            } else {
                $null
            }
            backup_file = $original.backupPath
        }
    }
    [System.IO.File]::WriteAllText(
        (Join-Path $backupDirectory 'original-files.json'),
        ($backupManifest | ConvertTo-Json -Depth 4),
        [System.Text.UTF8Encoding]::new($false))

    if (Test-Path -LiteralPath $LogPath) {
        Remove-Item -LiteralPath $LogPath -Force
    }

    $startedAtUtc = [DateTime]::UtcNow
    $process = Start-Process -FilePath $OmsiExecutable `
        -ArgumentList @('-windowed') `
        -WorkingDirectory $OmsiRoot `
        -WindowStyle Minimized `
        -PassThru

    $screenWidth = [OpenBusOmsiWindow]::GetSystemMetrics(0)
    $screenHeight = [OpenBusOmsiWindow]::GetSystemMetrics(1)
    $targetWidth = [Math]::Min($WindowWidth, [Math]::Floor($screenWidth * 0.75))
    $targetHeight = [Math]::Min($WindowHeight, [Math]::Floor($screenHeight * 0.75))
    if ($targetWidth -lt 800 -or $targetHeight -lt 600) {
        throw "Display is too small for the minimum safe OMSI window: ${screenWidth}x${screenHeight}"
    }

    $deadline = [DateTime]::UtcNow.AddSeconds($StartupTimeoutSeconds)
    $modeLine = $null
    do {
        $process.Refresh()
        if ($process.HasExited) {
            throw "OMSI exited before window-mode verification (code $($process.ExitCode))."
        }

        $ownedWindows = [OpenBusOmsiWindow]::ForProcess($process.Id)
        foreach ($window in $ownedWindows) {
            if ($window.Visible) {
                [void][OpenBusOmsiWindow]::ShowWindow($window.Handle, 6)
            }
        }
        $mainWindow = $ownedWindows |
            Where-Object { $_.ClassName -eq 'TForm_main' } |
            Select-Object -First 1

        if (Test-Path -LiteralPath $LogPath) {
            $logItem = Get-Item -LiteralPath $LogPath
            if ($logItem.LastWriteTimeUtc -ge $startedAtUtc) {
                $modeLine = Select-String -LiteralPath $LogPath `
                    -Pattern 'OMSI is working in (window|fullscreen) mode' `
                    -CaseSensitive:$false |
                    Select-Object -Last 1
            }
        }

        if ($modeLine -and $modeLine.Line -match 'fullscreen') {
            throw 'OMSI reported fullscreen mode; it was kept minimized and no input was sent.'
        }
        if ($null -ne $mainWindow -and $null -ne $modeLine) {
            break
        }
        Start-Sleep -Milliseconds 250
    } while ([DateTime]::UtcNow -lt $deadline)

    if ($null -eq $mainWindow) {
        throw "Timed out waiting for the owned OMSI main window (PID $($process.Id))."
    }
    if ($null -eq $modeLine -or $modeLine.Line -notmatch 'window mode') {
        throw 'A fresh OMSI window-mode log entry was not observed; no input was sent.'
    }

    $x = 40
    $y = 40
    if (-not [OpenBusOmsiWindow]::SetWindowPos(
        $mainWindow.Handle,
        [IntPtr]::Zero,
        $x,
        $y,
        [int]$targetWidth,
        [int]$targetHeight,
        0x0014)) {
        throw "Could not set a bounded window for OMSI PID $($process.Id)."
    }
    [void][OpenBusOmsiWindow]::ShowWindow($mainWindow.Handle, 9)
    $positionedHandle = $mainWindow.Handle
    $placementDeadline = [DateTime]::UtcNow.AddSeconds(10)
    $window = $null
    $bounded = $false
    do {
        $process.Refresh()
        if ($process.HasExited) {
            throw "OMSI exited while verifying its bounded window (code $($process.ExitCode))."
        }
        $ownedWindows = [OpenBusOmsiWindow]::ForProcess($process.Id)
        $mainWindow = $ownedWindows |
            Where-Object { $_.ClassName -eq 'TForm_main' } |
            Select-Object -First 1
        if ($null -eq $mainWindow) {
            $window = $null
        } elseif ($mainWindow.Handle -ne $positionedHandle) {
            if ([OpenBusOmsiWindow]::SetWindowPos(
                $mainWindow.Handle, [IntPtr]::Zero, $x, $y,
                [int]$targetWidth, [int]$targetHeight, 0x0014)) {
                [void][OpenBusOmsiWindow]::ShowWindow($mainWindow.Handle, 9)
                $positionedHandle = $mainWindow.Handle
            } else {
                $errorCode = [Runtime.InteropServices.Marshal]::GetLastWin32Error()
                if ($errorCode -ne 1400) {
                    throw "Could not position OMSI PID $($process.Id) in a bounded window (Win32 error $errorCode)."
                }
            }
            $window = $null
        } else {
            $window = $mainWindow
            $bounded = $window.Visible -and
                -not $window.Zoomed -and
                $window.X -ge 0 -and
                $window.Y -ge 0 -and
                ($window.X + $window.Width) -le $screenWidth -and
                ($window.Y + $window.Height) -le $screenHeight -and
                $window.Width -lt ($screenWidth * 0.8) -and
                $window.Height -lt ($screenHeight * 0.8) -and
                $window.ClientWidth -gt 0 -and
                $window.ClientHeight -gt 0
        }
        if (-not $bounded) {
            Start-Sleep -Milliseconds 200
        }
    } while (-not $bounded -and [DateTime]::UtcNow -lt $placementDeadline)
    if (-not $bounded) {
        $actualWindow = if ($null -eq $window) {
            'window not found'
        } else {
            '{0}x{1} at ({2},{3}), client {4}x{5}, visible={6}, zoomed={7}' -f
                $window.Width, $window.Height, $window.X, $window.Y,
                $window.ClientWidth, $window.ClientHeight, $window.Visible, $window.Zoomed
        }
        if ($null -ne $mainWindow) {
            [void][OpenBusOmsiWindow]::ShowWindow($mainWindow.Handle, 6)
        }
        throw "OMSIs window failed the non-maximized, sub-80%-of-display bounds check; it was minimized. Actual: $actualWindow; display: ${screenWidth}x${screenHeight}."
    }

    if ($PSBoundParameters.ContainsKey('ClientWidth')) {
        $outerWidth = $ClientWidth + $window.Width - $window.ClientWidth
        $outerHeight = $ClientHeight + $window.Height - $window.ClientHeight
        if ($outerWidth -le 0 -or $outerHeight -le 0 -or
            $outerWidth -ge ($screenWidth * 0.8) -or $outerHeight -ge ($screenHeight * 0.8) -or
            ($window.X + $outerWidth) -gt $screenWidth -or
            ($window.Y + $outerHeight) -gt $screenHeight) {
            [void][OpenBusOmsiWindow]::ShowWindow($mainWindow.Handle, 6)
            throw 'The requested client size cannot fit inside the bounded window policy.'
        }
        if (-not [OpenBusOmsiWindow]::SetWindowPos(
            $mainWindow.Handle, [IntPtr]::Zero, $window.X, $window.Y, $outerWidth, $outerHeight, 0x0014)) {
            [void][OpenBusOmsiWindow]::ShowWindow($mainWindow.Handle, 6)
            throw 'Could not set the requested OMSI client size.'
        }
        Start-Sleep -Milliseconds 300
        $window = [OpenBusOmsiWindow]::ForProcess($process.Id) |
            Where-Object { $_.Handle -eq $mainWindow.Handle } |
            Select-Object -First 1
        if ($null -eq $window -or -not $window.Visible -or $window.Zoomed -or
            $window.ClientWidth -ne $ClientWidth -or $window.ClientHeight -ne $ClientHeight -or
            $window.X -lt 0 -or $window.Y -lt 0 -or
            ($window.X + $window.Width) -gt $screenWidth -or
            ($window.Y + $window.Height) -gt $screenHeight -or
            $window.Width -ge ($screenWidth * 0.8) -or
            $window.Height -ge ($screenHeight * 0.8)) {
            [void][OpenBusOmsiWindow]::ShowWindow($mainWindow.Handle, 6)
            throw 'The requested OMSI client size or safe window bounds could not be verified.'
        }
    }

    if (Test-Path -LiteralPath $LogPath) {
        Copy-Item -LiteralPath $LogPath -Destination (Join-Path $CaptureDirectory 'omsi-startup.log')
    }
    $manifest = [ordered]@{
        omsi_root = $OmsiRoot
        process_id = $process.Id
        started_at_utc = $startedAtUtc.ToString('o')
        mode_log_line = $modeLine.Line
        screen = [ordered]@{ width = $screenWidth; height = $screenHeight }
        window = [ordered]@{
            title = $window.Title
            x = $window.X
            y = $window.Y
            width = $window.Width
            height = $window.Height
            client_x = $window.ClientX
            client_y = $window.ClientY
            client_width = $window.ClientWidth
            client_height = $window.ClientHeight
            zoomed = $window.Zoomed
        }
        screenshot_count = 0
        latest_screenshot = $null
        input_sent = $false
        map_opened_by_harness = $false
        operator_must_select_map = $true
        map_name = $null
        spawn_name = $null
        map_load_verified_at_utc = $null
        map_load_warning_count = $null
    }
    $manifestPath = Join-Path $CaptureDirectory 'omsi-window-state.json'
    $json = $manifest | ConvertTo-Json -Depth 6
    [System.IO.File]::WriteAllText(
        $manifestPath,
        $json,
        [System.Text.UTF8Encoding]::new($false))

    Write-Output "OMSI window verified at $($window.Width)x$($window.Height), client $($window.ClientWidth)x$($window.ClientHeight), on ${screenWidth}x${screenHeight}."
    if ($PSBoundParameters.ContainsKey('MapName')) {
        if ($AllowBackgroundWindowMessages) {
            Write-Output "Attempting background window-message automation for map '$MapName' at spawn '$SpawnName'."
        } else {
            Write-Output "Attempting to load map '$MapName' at spawn '$SpawnName'. If Windows blocks activation, focus the OMSI dialog within $ForegroundTimeoutSeconds seconds."
        }
        $mapHelper = Join-Path $PSScriptRoot 'OmsiRunner\OpenMap.ps1'
        if (-not (Test-Path -LiteralPath $mapHelper -PathType Leaf)) {
            throw "The OMSI map helper is missing: $mapHelper"
        }
        $manifest.input_sent = $true
        $manifest.map_name = $MapName
        $manifest.spawn_name = $SpawnName
        $manifestJson = $manifest | ConvertTo-Json -Depth 6
        [System.IO.File]::WriteAllText(
            $manifestPath,
            $manifestJson,
            [System.Text.UTF8Encoding]::new($false))
        $mapResultJson = & $mapHelper `
            -WindowStateFile $manifestPath `
            -MapName $MapName `
            -SpawnName $SpawnName `
            -TimeoutSeconds $MapLoadTimeoutSeconds `
            -ForegroundTimeoutSeconds $ForegroundTimeoutSeconds `
            -AllowBackgroundWindowMessages:$AllowBackgroundWindowMessages `
            -AllowPersistentChanges
        $mapResult = ($mapResultJson -join "`n") | ConvertFrom-Json
        if ($mapResult.process_id -ne $process.Id -or
            $mapResult.map -ne $MapName -or
            $mapResult.spawn -ne $SpawnName -or
            -not $mapResult.map_loaded) {
            throw 'The OMSI map helper did not return verified results for the owned process and requested map/spawn.'
        }
        $manifest.map_opened_by_harness = $true
        $manifest.operator_must_select_map = $false
        $manifest.map_name = $MapName
        $manifest.spawn_name = $SpawnName
        $manifest.map_load_verified_at_utc = [DateTime]::UtcNow.ToString('o')
        $manifest.map_load_warning_count = $mapResult.warning_count
        $manifest.map_load_errors = @($mapResult.errors)
        $manifestJson = $manifest | ConvertTo-Json -Depth 6
        [System.IO.File]::WriteAllText(
            $manifestPath,
            $manifestJson,
            [System.Text.UTF8Encoding]::new($false))
        Write-Output "OMSI reported the requested map and spawn loaded. Warnings: $($mapResult.warning_count). Logged errors: $(@($mapResult.errors).Count)."
    } else {
        Write-Output ("No keyboard or mouse input was sent. Capture directory: " + $CaptureDirectory)
    }

    if ($PreflightOnly) {
        [void]$process.CloseMainWindow()
        if (-not $process.WaitForExit(10000)) {
            Write-Warning "OMSI PID $($process.Id) did not close normally; stopping the process started by this preflight."
            $process.Kill()
            if (-not $process.WaitForExit(10000)) {
                throw "Preflight passed, but OMSI PID $($process.Id) did not exit. Original files are backed up at $backupDirectory."
            }
        }
    } else {
        Add-Type -AssemblyName System.Drawing
        Write-Output 'While OMSI is foreground, the harness refreshes omsi-current.png every five seconds. Close OMSI to finish and restore its saved configuration and log; map-load runs also restore the station files.'
        if ($PSBoundParameters.ContainsKey('MapName')) {
            Write-Output 'The map-load request has completed; inspect the map and capture before closing OMSI.'
        }
        $lastCaptureAttemptUtc = [DateTime]::MinValue
        while ($true) {
            $process.Refresh()
            if ($process.HasExited) {
                break
            }
            $currentWindow = [OpenBusOmsiWindow]::ForProcess($process.Id) |
                Where-Object { $_.Handle -eq $mainWindow.Handle } |
                Select-Object -First 1
            if ($null -eq $currentWindow) {
                throw "OMSI PID $($process.Id) lost its main window. Close it to restore saved files."
            }
            $stillBounded = $currentWindow.Visible -and
                -not $currentWindow.Zoomed -and
                $currentWindow.X -ge 0 -and
                $currentWindow.Y -ge 0 -and
                ($currentWindow.X + $currentWindow.Width) -le $screenWidth -and
                ($currentWindow.Y + $currentWindow.Height) -le $screenHeight -and
                $currentWindow.Width -lt ($screenWidth * 0.8) -and
                $currentWindow.Height -lt ($screenHeight * 0.8)
            if (-not $stillBounded) {
                [void][OpenBusOmsiWindow]::ShowWindow($mainWindow.Handle, 6)
                throw "OMSI PID $($process.Id) left the verified window bounds and was minimized. Close it to restore saved files."
            }
            $nowUtc = [DateTime]::UtcNow
            if ([OpenBusOmsiWindow]::GetForegroundWindow() -eq $mainWindow.Handle -and
                ($nowUtc - $lastCaptureAttemptUtc).TotalSeconds -ge 5) {
                $lastCaptureAttemptUtc = $nowUtc
                $bitmap = [System.Drawing.Bitmap]::new(
                    $currentWindow.Width,
                    $currentWindow.Height)
                $graphics = [System.Drawing.Graphics]::FromImage($bitmap)
                try {
                    $graphics.CopyFromScreen(
                        $currentWindow.X,
                        $currentWindow.Y,
                        0,
                        0,
                        $bitmap.Size)
                    $temporaryScreenshot = Join-Path $CaptureDirectory 'omsi-current.tmp.png'
                    $bitmap.Save($temporaryScreenshot, [System.Drawing.Imaging.ImageFormat]::Png)
                    Move-Item -LiteralPath $temporaryScreenshot -Destination $screenshotPath -Force
                    $screenshotCount++
                    $lastScreenshotUtc = $nowUtc
                    $manifest.screenshot_count = $screenshotCount
                    $manifest.latest_screenshot = $lastScreenshotUtc.ToString('o')
                    $updatedJson = $manifest | ConvertTo-Json -Depth 6
                    [System.IO.File]::WriteAllText(
                        $manifestPath,
                        $updatedJson,
                        [System.Text.UTF8Encoding]::new($false))
                } finally {
                    $graphics.Dispose()
                    $bitmap.Dispose()
                }
            }
            Start-Sleep -Milliseconds 500
        }
    }
} catch {
    $runError = $_
    throw
} finally {
    if ($null -ne $process) {
        $process.Refresh()
        if (-not $process.HasExited) {
            [void]$process.CloseMainWindow()
            [void]$process.WaitForExit(10000)
            $process.Refresh()
        }
    }

    if ($null -eq $process -or $process.HasExited) {
        if (Test-Path -LiteralPath $LogPath) {
            Copy-Item -LiteralPath $LogPath `
                -Destination (Join-Path $CaptureDirectory 'omsi-final.log') `
                -Force
        }
        foreach ($path in $restorePaths) {
            $original = $originalFiles[$path]
            if ($original.exists) {
                [System.IO.File]::WriteAllBytes($path, $original.bytes)
                $attributes = [System.Enum]::ToObject(
                    [System.IO.FileAttributes],
                    [int]$original.attributes)
                [System.IO.File]::SetAttributes($path, $attributes)
                [System.IO.File]::SetLastWriteTimeUtc($path, $original.lastWriteTimeUtc)
            } elseif (Test-Path -LiteralPath $path) {
                Remove-Item -LiteralPath $path -Force
            }
        }
        $settingsRestored = $true
        if (Test-Path -LiteralPath $backupDirectory) {
            Remove-Item -LiteralPath $backupDirectory -Recurse -Force
        }
    } else {
        Write-Warning "OMSI PID $($process.Id) is still running. Close it before restoring the saved files in $backupDirectory."
    }

    if ($null -ne $runError -and -not $settingsRestored) {
        Write-Warning "Settings backup retained for recovery: $backupDirectory"
    }
}
