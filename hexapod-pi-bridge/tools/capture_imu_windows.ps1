param(
    [Parameter(Mandatory=$true)][string]$Port,
    [ValidateRange(1,921600)][int]$Baud = 115200,
    [ValidateRange(1,60)][int]$Seconds = 10,
    [Parameter(Mandatory=$true)][string]$OutputPath
)
$ErrorActionPreference = 'Stop'
# Deliberately no Write(), calibration, query, reset or flow-control commands.
$imuPort = [System.IO.Ports.SerialPort]::new($Port,$Baud,[System.IO.Ports.Parity]::None,8,[System.IO.Ports.StopBits]::One)
$imuPort.Handshake = [System.IO.Ports.Handshake]::None
$imuPort.DtrEnable = $false
$imuPort.RtsEnable = $false
$imuPort.ReadTimeout = 100
$imuFile = $null
$imuWriter = $null
try {
    $imuFile = [System.IO.File]::Open($OutputPath,[System.IO.FileMode]::CreateNew,[System.IO.FileAccess]::Write,[System.IO.FileShare]::Read)
    $imuWriter = [System.IO.StreamWriter]::new($imuFile,[System.Text.UTF8Encoding]::new($false))
    $imuPort.Open()
    $imuClock = [System.Diagnostics.Stopwatch]::StartNew()
    $imuHeader = @{record='header';schema_version=1;port=$Port;baud=$Baud;started_utc=[DateTime]::UtcNow.ToString('o');mode='read-only';duration_requested_s=$Seconds}
    $imuWriter.WriteLine(($imuHeader | ConvertTo-Json -Compress))
    $imuWriter.Flush()
    Write-Output "Read-only capture active on $Port for $Seconds seconds. Keep still until the operator cue."
    $imuBuffer = [byte[]]::new(4096)
    $imuTotal = 0
    while($imuClock.Elapsed.TotalSeconds -lt $Seconds) {
        try { $imuCount = $imuPort.Read($imuBuffer,0,$imuBuffer.Length) }
        catch [System.TimeoutException] { continue }
        $imuTotal += $imuCount
        $imuChunk = @{record='chunk';elapsed_ns=[long]($imuClock.Elapsed.TotalMilliseconds * 1000000);hex=[BitConverter]::ToString($imuBuffer,0,$imuCount).Replace('-','')}
        $imuWriter.WriteLine(($imuChunk | ConvertTo-Json -Compress))
    }
    $imuEnd = @{record='end';elapsed_ns=[long]($imuClock.Elapsed.TotalMilliseconds * 1000000);bytes=$imuTotal}
    $imuWriter.WriteLine(($imuEnd | ConvertTo-Json -Compress))
    Write-Output "Read-only capture: $imuTotal bytes from $Port at $Baud baud -> $OutputPath"
} finally {
    if($imuPort.IsOpen) { $imuPort.Close() }
    $imuPort.Dispose()
    if($null -ne $imuWriter) { $imuWriter.Dispose() }
    elseif($null -ne $imuFile) { $imuFile.Dispose() }
}
