param(
    [Parameter(Mandatory=$true)][string]$Port,
    [ValidateSet(115200)][int]$Baud = 115200,
    [ValidateRange(10,60)][int]$Seconds = 60,
    [string]$OutputPath,
    [switch]$ApplyCalibration,
    [switch]$DryRun
)
$ErrorActionPreference = 'Stop'
# One deliberate magnetometer calibration START, never clear/reset or change
# fusion mode. Existing coefficients cannot be backed up over this protocol.
[byte[]]$imuCalibrationCommand = 0x7E,0x23,0x07,0x71,0x01,0x5F,0x79
$imuCommandHex = [BitConverter]::ToString($imuCalibrationCommand).Replace('-','')
if ($DryRun) {
    @{mode='magnetometer-calibration-dry-run';port=$Port;baud=$Baud;command_hex=$imuCommandHex;opens_port=$false;updates_stored_calibration=$true} | ConvertTo-Json -Compress
    return
}
if (-not $ApplyCalibration) {
    throw 'A real calibration requires ApplyCalibration and an operator ready to rotate the device.'
}
if ([string]::IsNullOrWhiteSpace($OutputPath)) {
    throw 'OutputPath is required; existing files cannot be overwritten.'
}
$imuPort = [System.IO.Ports.SerialPort]::new($Port,$Baud,[System.IO.Ports.Parity]::None,8,[System.IO.Ports.StopBits]::One)
$imuPort.Handshake = [System.IO.Ports.Handshake]::None
$imuPort.DtrEnable = $false
$imuPort.RtsEnable = $false
$imuPort.ReadTimeout = 100
$imuPort.WriteTimeout = 500
$imuFile = $null
$imuWriter = $null
try {
    $imuFile = [System.IO.File]::Open($OutputPath,[System.IO.FileMode]::CreateNew,[System.IO.FileAccess]::Write,[System.IO.FileShare]::Read)
    $imuWriter = [System.IO.StreamWriter]::new($imuFile,[System.Text.UTF8Encoding]::new($false))
    $imuPort.Open()
    $imuClock = [System.Diagnostics.Stopwatch]::StartNew()
    $imuHeader = @{record='header';schema_version=1;port=$Port;baud=$Baud;started_utc=[DateTime]::UtcNow.ToString('o');mode='magnetometer-calibration';duration_requested_s=$Seconds;command_hex=$imuCommandHex;updates_stored_calibration=$true}
    $imuWriter.WriteLine(($imuHeader | ConvertTo-Json -Compress))
    $imuWriter.Flush()
    $imuPort.Write($imuCalibrationCommand,0,$imuCalibrationCommand.Length)
    $imuTx = @{record='tx';elapsed_ns=[long]($imuClock.Elapsed.TotalMilliseconds * 1000000);hex=$imuCommandHex}
    $imuWriter.WriteLine(($imuTx | ConvertTo-Json -Compress))
    $imuWriter.Flush()
    Write-Output "One magnetometer calibration-start command sent to $Port. Rotate through all axes; recording for $Seconds seconds."
    $imuBuffer = [byte[]]::new(4096)
    $imuTotal = 0
    while ($imuClock.Elapsed.TotalSeconds -lt $Seconds) {
        try { $imuCount = $imuPort.Read($imuBuffer,0,$imuBuffer.Length) }
        catch [System.TimeoutException] { continue }
        $imuTotal += $imuCount
        $imuChunk = @{record='chunk';elapsed_ns=[long]($imuClock.Elapsed.TotalMilliseconds * 1000000);hex=[BitConverter]::ToString($imuBuffer,0,$imuCount).Replace('-','')}
        $imuWriter.WriteLine(($imuChunk | ConvertTo-Json -Compress))
    }
    $imuEnd = @{record='end';elapsed_ns=[long]($imuClock.Elapsed.TotalMilliseconds * 1000000);bytes=$imuTotal}
    $imuWriter.WriteLine(($imuEnd | ConvertTo-Json -Compress))
    Write-Output "Calibration capture complete: $imuTotal received bytes -> $OutputPath. Capture expiry does not cancel module calibration; verify its status reply."
} finally {
    if ($imuPort.IsOpen) { $imuPort.Close() }
    $imuPort.Dispose()
    if ($null -ne $imuWriter) { $imuWriter.Dispose() }
    elseif ($null -ne $imuFile) { $imuFile.Dispose() }
}
