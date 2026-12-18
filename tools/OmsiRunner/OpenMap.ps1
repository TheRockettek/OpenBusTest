[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [string]$WindowStateFile,
    [Parameter(Mandatory = $true)]
    [string]$MapName,
    [Parameter(Mandatory = $true)]
    [string]$SpawnName,
    [ValidateRange(10, 600)]
    [int]$TimeoutSeconds = 180,
    [ValidateRange(1, 120)]
    [int]$ForegroundTimeoutSeconds = 30,
    [switch]$AllowBackgroundWindowMessages,
    [switch]$AllowPersistentChanges
)

$ErrorActionPreference = 'Stop'
if (-not $AllowPersistentChanges) {
    throw 'Loading a map can modify OMSI saves and generated files. Use a disposable installation and explicitly pass -AllowPersistentChanges.'
}
if ([string]::IsNullOrWhiteSpace($MapName) -or [string]::IsNullOrWhiteSpace($SpawnName)) {
    throw 'MapName and SpawnName must not be empty.'
}

Add-Type -AssemblyName UIAutomationClient
Add-Type -AssemblyName UIAutomationTypes
Add-Type -TypeDefinition @'
using System;
using System.Runtime.InteropServices;
using System.Text;
public static class OpenBusOmsiMapWindow {
    [DllImport("user32.dll")] public static extern IntPtr GetForegroundWindow();
    [DllImport("user32.dll")] public static extern bool SetForegroundWindow(IntPtr h);
    [DllImport("user32.dll")] public static extern bool IsZoomed(IntPtr h);
    [DllImport("user32.dll")] public static extern int GetSystemMetrics(int index);
    [DllImport("user32.dll")] public static extern uint GetWindowThreadProcessId(IntPtr h, out uint pid);
    [DllImport("user32.dll")] public static extern int GetDlgCtrlID(IntPtr h);
    [DllImport("user32.dll", CharSet=CharSet.Unicode)] public static extern IntPtr GetProp(IntPtr h, string name);
    [DllImport("kernel32.dll", SetLastError=true)] private static extern IntPtr OpenProcess(uint access, bool inherit, uint pid);
    [DllImport("kernel32.dll", SetLastError=true)] private static extern bool ReadProcessMemory(IntPtr process, IntPtr address, byte[] bytes, int size, out IntPtr read);
    [DllImport("kernel32.dll")] private static extern bool CloseHandle(IntPtr handle);
    [DllImport("user32.dll", SetLastError=true)] public static extern bool PostMessage(IntPtr h, uint msg, IntPtr w, IntPtr l);
    [DllImport("user32.dll", CharSet=CharSet.Unicode, SetLastError=true)]
    private static extern IntPtr SendMessageTimeout(IntPtr h, uint msg, IntPtr w, IntPtr l, uint flags, uint timeout, out UIntPtr result);
    [DllImport("user32.dll", CharSet=CharSet.Unicode, SetLastError=true, EntryPoint="SendMessageTimeoutW")]
    private static extern IntPtr SendTextTimeout(IntPtr h, uint msg, IntPtr w, StringBuilder l, uint flags, uint timeout, out UIntPtr result);
    public static long Send(IntPtr h, uint msg, int w) {
        UIntPtr result;
        if (SendMessageTimeout(h, msg, new IntPtr(w), IntPtr.Zero, 2, 2000, out result) == IntPtr.Zero)
            throw new System.ComponentModel.Win32Exception(Marshal.GetLastWin32Error(), "OMSI control did not respond.");
        return unchecked((int)result.ToUInt64());
    }
    public static string Text(IntPtr h, uint message, int index, int length) {
        UIntPtr result;
        var buffer = new StringBuilder(length + 1);
        if (SendTextTimeout(h, message, new IntPtr(index), buffer, 2, 2000, out result) == IntPtr.Zero)
            throw new System.ComponentModel.Win32Exception(Marshal.GetLastWin32Error(), "OMSI control did not respond.");
        return buffer.ToString();
    }
    public static bool NoBusesSelected(uint pid, IntPtr window) {
        IntPtr form = GetProp(window, "Delphi" + pid.ToString("X8"));
        if (form == IntPtr.Zero) throw new InvalidOperationException("Cannot locate the Delphi start form.");
        IntPtr process = OpenProcess(0x410, false, pid);
        if (process == IntPtr.Zero) throw new System.ComponentModel.Win32Exception(Marshal.GetLastWin32Error());
        try {
            var bytes = new byte[4];
            IntPtr read;
            if (!ReadProcessMemory(process, new IntPtr(form.ToInt64() + 0x438), bytes, bytes.Length, out read) || read.ToInt64() != bytes.Length)
                throw new System.ComponentModel.Win32Exception(Marshal.GetLastWin32Error(), "Cannot read the start-mode control.");
            uint control = BitConverter.ToUInt32(bytes, 0);
            if (control == 0) throw new InvalidOperationException("The start-mode control is null.");
            var value = new byte[1];
            if (!ReadProcessMemory(process, new IntPtr((long)control + 0x11), value, 1, out read) || read.ToInt64() != 1)
                throw new System.ComponentModel.Win32Exception(Marshal.GetLastWin32Error(), "Cannot read the start-mode selection.");
            return value[0] != 0;
        } finally { CloseHandle(process); }
    }
}
'@

$state = Get-Content -LiteralPath $WindowStateFile -Raw | ConvertFrom-Json
$pidValue = [int]$state.process_id
$process = Get-Process -Id $pidValue -ErrorAction Stop
$expected = [IO.Path]::GetFullPath((Join-Path $state.omsi_root 'Omsi.exe'))
if ($process.Path -ne $expected -or
    [Math]::Abs(($process.StartTime.ToUniversalTime() - [DateTime]::Parse($state.started_at_utc).ToUniversalTime()).TotalSeconds) -gt 2) {
    throw 'The window-state file does not identify this OMSI process.'
}
if ((Get-FileHash -LiteralPath $expected -Algorithm SHA256).Hash -ne
    '7DAB063D1F62E73B3A2C7A6AC1921D7EDF5E5DB0FBC731481D117EEC8DE7D759') {
    throw 'This experimental menu automation only supports the tested OMSI 2.3.004 executable.'
}
$other = @(Get-Process -Name Omsi -ErrorAction SilentlyContinue)
if ($other.Count -ne 1 -or $other[0].Id -ne $pidValue) {
    throw 'Exactly the owned OMSI process must be running.'
}
$logPath = Join-Path $state.omsi_root 'logfile.txt'
if (-not (Test-Path -LiteralPath $logPath -PathType Leaf)) { throw 'The owned OMSI log is missing.' }
$originalLog = Get-Content -LiteralPath $logPath -Raw
$deadline = [DateTime]::UtcNow.AddSeconds($TimeoutSeconds)
$root = [System.Windows.Automation.AutomationElement]::RootElement
$ownerCondition = [System.Windows.Automation.PropertyCondition]::new(
    [System.Windows.Automation.AutomationElement]::ProcessIdProperty, $pidValue)

function Find-Window([string]$className) {
    $windows = @($root.FindAll([System.Windows.Automation.TreeScope]::Children, $ownerCondition) |
        Where-Object { $_.Current.ClassName -eq $className -and -not $_.Current.IsOffscreen })
    if ($windows.Count -gt 1) { throw "More than one visible $className window belongs to OMSI." }
    if ($windows.Count -eq 1) { return $windows[0] }
    return $null
}
function Check-Window($element, [switch]$RequireForeground) {
    $process.Refresh()
    if ($process.HasExited) { throw 'OMSI exited; the requested action may have had an unknown outcome.' }
    $handle = [IntPtr]$element.Current.NativeWindowHandle
    $owner = [uint32]0
    [void][OpenBusOmsiMapWindow]::GetWindowThreadProcessId($handle, [ref]$owner)
    if ($handle -eq [IntPtr]::Zero -or $owner -ne $pidValue) { throw 'OMSI window ownership changed.' }
    if ($RequireForeground -and [OpenBusOmsiMapWindow]::GetForegroundWindow() -ne $handle) {
        throw 'The owned OMSI dialog is not foreground; no further input was sent.'
    }
    return $handle
}
function Wait-ForForeground($element) {
    $handle = Check-Window $element
    $focusDeadline = [DateTime]::UtcNow.AddSeconds($ForegroundTimeoutSeconds)
    while ([DateTime]::UtcNow -lt $focusDeadline) {
        if ([OpenBusOmsiMapWindow]::GetForegroundWindow() -eq $handle) {
            return (Check-Window $element)
        }
        [void][OpenBusOmsiMapWindow]::SetForegroundWindow($handle)
        Start-Sleep -Milliseconds 200
        $handle = Check-Window $element
    }
    throw "Windows did not grant foreground focus to the owned OMSI dialog within $ForegroundTimeoutSeconds seconds. Focus it manually and retry; no dialog input was sent."
}
function Prepare-InteractionWindow($element) {
    if ($AllowBackgroundWindowMessages) {
        return (Check-Window $element)
    }
    return (Wait-ForForeground $element)
}
function Check-InteractionWindow($element) {
    if ($AllowBackgroundWindowMessages) {
        return (Check-Window $element)
    }
    return (Check-Window $element -RequireForeground)
}
function Find-Child($window, [string]$className, [string]$name = '') {
    $children = @($window.FindAll([System.Windows.Automation.TreeScope]::Descendants,
        [System.Windows.Automation.Condition]::TrueCondition) |
        Where-Object { $_.Current.ClassName -eq $className -and
            ($name -eq '' -or $_.Current.Name -eq $name) -and $_.Current.IsEnabled -and -not $_.Current.IsOffscreen })
    return $children
}
function Find-UniqueItem([IntPtr]$handle, [uint32]$countMessage, [uint32]$lengthMessage,
                         [uint32]$textMessage, [string]$name) {
    $count = [OpenBusOmsiMapWindow]::Send($handle, $countMessage, 0)
    if ($count -lt 0 -or $count -gt 10000) { throw 'Unexpected OMSI list length.' }
    $matches = @()
    for ($i = 0; $i -lt $count; $i++) {
        $length = [OpenBusOmsiMapWindow]::Send($handle, $lengthMessage, $i)
        if ($length -lt 0 -or $length -gt 4096) { throw 'Unexpected OMSI list item length.' }
        if ([OpenBusOmsiMapWindow]::Text($handle, $textMessage, $i, $length) -eq $name) { $matches += $i }
    }
    if ($matches.Count -ne 1) { throw "Expected one '$name' entry, found $($matches.Count)." }
    return $matches[0]
}
function Post([IntPtr]$handle, [uint32]$message, [IntPtr]$w, [IntPtr]$l) {
    if (-not [OpenBusOmsiMapWindow]::PostMessage($handle, $message, $w, $l)) {
        throw 'Could not deliver OMSI dialog input; the action may have an unknown outcome.'
    }
}

$start = $null
do {
    $process.Refresh()
    if ($process.HasExited) { throw 'OMSI exited before its start dialog appeared.' }
    $start = Find-Window 'Tform_start'
    if ($null -eq $start) { Start-Sleep -Milliseconds 200 }
} while ($null -eq $start -and [DateTime]::UtcNow -lt $deadline)
if ($null -eq $start) { throw 'Timed out waiting for the OMSI start dialog.' }
$handle = Prepare-InteractionWindow $start
$rect = $start.Current.BoundingRectangle
if ($rect.Width -ne 1000 -or $rect.Height -ne 768) {
    throw 'The start dialog does not have the tested 1000x768 layout; refusing coordinate input.'
}
$screenWidth = [OpenBusOmsiMapWindow]::GetSystemMetrics(0)
$screenHeight = [OpenBusOmsiMapWindow]::GetSystemMetrics(1)
if ($screenWidth -le 0 -or $screenHeight -le 0 -or
    $screenWidth -ne $state.screen.width -or $screenHeight -ne $state.screen.height -or
    $rect.X -lt 0 -or $rect.Y -lt 0 -or $rect.Right -gt $screenWidth -or $rect.Bottom -gt $screenHeight) {
    throw 'The display or start-dialog bounds changed since window verification.'
}
$main = Find-Window 'TForm_main'
if ($null -eq $main) { throw 'The bounded OMSI main window is not visible.' }
$mainHandle = Check-Window $main
$mainRect = $main.Current.BoundingRectangle
if ([OpenBusOmsiMapWindow]::IsZoomed($mainHandle) -or
    $mainRect.Width -ge 0.8 * $screenWidth -or $mainRect.Height -ge 0.8 * $screenHeight -or
    $mainRect.X -lt 0 -or $mainRect.Y -lt 0 -or
    $mainRect.Right -gt $screenWidth -or $mainRect.Bottom -gt $screenHeight) {
    throw 'The OMSI main window is outside the bounded-window policy.'
}
$combos = @(Find-Child $start 'TComboBox')
$mapCombo = @($combos | Where-Object {
    $r = $_.Current.BoundingRectangle
    ($r.X - $rect.X) -ge 700 -and ($r.Y - $rect.Y) -lt 60
})
if ($mapCombo.Count -ne 1) { throw 'Cannot uniquely identify the start dialog map list.' }
$combo = Check-Window $mapCombo[0]

$point = [IntPtr]((111 -shl 16) -bor 740)
$null = Check-InteractionWindow $start
Post $handle 0x201 ([IntPtr]1) $point
Post $handle 0x202 ([IntPtr]::Zero) $point
$mapListDeadline = [DateTime]::UtcNow.AddSeconds(30)
if ($deadline -lt $mapListDeadline) { $mapListDeadline = $deadline }
$lastMapListError = $null
do {
    Start-Sleep -Milliseconds 200
    $null = Check-InteractionWindow $start
    try {
        $count = [OpenBusOmsiMapWindow]::Send($combo, 0x146, 0)
        $lastMapListError = $null
    } catch {
        $inner = $_.Exception.InnerException
        if ($_.Exception -is [System.ComponentModel.Win32Exception]) {
            $inner = $_.Exception
        }
        while ($null -ne $inner -and $inner -isnot [System.ComponentModel.Win32Exception]) {
            $inner = $inner.InnerException
        }
        if ($inner -isnot [System.ComponentModel.Win32Exception]) {
            throw
        }
        $count = 0
        $lastMapListError = $inner
    }
} while (($count -eq 0 -or $null -ne $lastMapListError) -and [DateTime]::UtcNow -lt $mapListDeadline)
if ($null -ne $lastMapListError) {
    throw "OMSI did not respond to map-list queries within 30 seconds: $($lastMapListError.Message)"
}
if ($count -eq 0) { throw 'The map list remained empty after selecting the no-buses mode.' }
if ($count -lt 0 -or $count -gt 10000) { throw 'Unexpected OMSI map-list length.' }
if (-not [OpenBusOmsiMapWindow]::NoBusesSelected([uint32]$pidValue, $handle)) {
    throw 'The no-buses startup mode was not selected; no map was started.'
}
$index = Find-UniqueItem $combo 0x146 0x149 0x148 $MapName
if ([OpenBusOmsiMapWindow]::Send($combo, 0x147, 0) -ne $index) {
    $controlId = [OpenBusOmsiMapWindow]::GetDlgCtrlID($combo)
    if ($controlId -lt 0) { throw 'Unexpected OMSI map control ID.' }
    if ([OpenBusOmsiMapWindow]::Send($combo, 0x14e, $index) -ne $index) { throw 'Could not select the map.' }
    $commandId = $controlId -band 0xffff
    Post $handle 0x111 ([IntPtr]($commandId -bor (1 -shl 16))) $combo
    Start-Sleep -Milliseconds 300
    $null = Check-InteractionWindow $start
    if ([OpenBusOmsiMapWindow]::Send($combo, 0x147, 0) -ne $index) { throw 'The map selection did not persist.' }
}
$point = [IntPtr]((750 -shl 16) -bor 120)
$null = Check-InteractionWindow $start
Post $handle 0x201 ([IntPtr]1) $point
Post $handle 0x202 ([IntPtr]::Zero) $point

do {
    Start-Sleep -Milliseconds 300
    $process.Refresh()
    if ($process.HasExited) { throw 'OMSI exited while loading; the outcome is unknown.' }
    $spawn = Find-Window 'Tform_setpos'
} while ($null -eq $spawn -and [DateTime]::UtcNow -lt $deadline)
if ($null -eq $spawn) { throw 'Timed out waiting for the spawn dialog; map loading may still continue.' }
$null = Prepare-InteractionWindow $spawn
$lists = @(Find-Child $spawn 'TListBox')
$buttons = @(Find-Child $spawn 'TButton' 'OK')
if ($lists.Count -ne 1 -or $buttons.Count -ne 1) { throw 'Cannot uniquely identify the spawn list and OK button.' }
$null = Check-InteractionWindow $spawn
$list = Check-Window $lists[0]
$button = Check-Window $buttons[0]
$index = Find-UniqueItem $list 0x18b 0x18a 0x189 $SpawnName
$null = Check-InteractionWindow $spawn
if ([OpenBusOmsiMapWindow]::Send($list, 0x186, $index) -ne $index) { throw 'Could not select the spawn location.' }
$null = Check-InteractionWindow $spawn
Post $button 0x00f5 ([IntPtr]::Zero) ([IntPtr]::Zero)

do {
    Start-Sleep -Milliseconds 500
    $process.Refresh()
    if ($process.HasExited) { throw 'OMSI exited after spawn selection; the outcome is unknown.' }
    $currentLog = Get-Content -LiteralPath $logPath -Raw
    if (-not $currentLog.StartsWith($originalLog)) { throw 'OMSI log changed unexpectedly; cannot verify map readiness.' }
    $newLog = $currentLog.Substring($originalLog.Length)
} while (($newLog -notmatch '(?m)Information:\s+Map loaded\s*$' -or
    $newLog -notmatch '(?m)Information:\s+Set Initial Render States\.\.\.\s*$') -and [DateTime]::UtcNow -lt $deadline)
if ($newLog -notmatch '(?m)Information:\s+Map loaded\s*$' -or
    $newLog -notmatch '(?m)Information:\s+Set Initial Render States\.\.\.\s*$') {
    throw 'Timed out waiting for OMSI map and render-state evidence; the outcome is unknown.'
}
Start-Sleep -Seconds 3
$process.Refresh()
if ($process.HasExited) { throw 'OMSI exited after map loading; the outcome is unknown.' }
$currentLog = Get-Content -LiteralPath $logPath -Raw
if (-not $currentLog.StartsWith($originalLog)) { throw 'OMSI log changed unexpectedly; cannot verify map readiness.' }
$newLog = $currentLog.Substring($originalLog.Length)
$errors = @($newLog -split "`r?`n" | Where-Object { $_ -match '\bError:\s' })
$warnings = @($newLog -split "`r?`n" | Where-Object { $_ -match '\bWarning:\s' }).Count
[pscustomobject]@{ process_id=$pidValue; map=$MapName; spawn=$SpawnName; map_loaded=$true;
    warning_count=$warnings; errors=@($errors);
    note='Inspect reported errors and warnings; log evidence does not prove complete assets or correct rendering.' } |
    ConvertTo-Json -Compress
