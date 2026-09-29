param(
    [Parameter(Mandatory=$true)][string]$Port,
    [ValidateSet(115200)][int]$Baud = 115200,
    [ValidateRange(1,10)][int]$Seconds = 3,
    [string]$OutputPath,
    [switch]$DryRun
)
$ErrorActionPreference = 'Stop'
# Exactly one supported non-mutating request. No arbitrary function, parameter,
# calibration, algorithm, flash reset or output-rate command is exposed.
[byte[]]$imuVersionQuery = 0x7E,0x23,0x07,0x80,0x01,0x00,0x29
$imuQueryHex = [BitConverter]::ToString($imuVersionQuery).Replace('-','')
if ($DryRun) {
    @{mode='firmware-query-dry-run';port=$Port;baud=$Baud;query_hex=$imuQueryHex;opens_port=$false} | ConvertTo-Json -Compress
    return
}
if ([string]::IsNullOrWhiteSpace($OutputPath)) {
    throw 'OutputPath is required for a real query; existing files cannot be overwritten.'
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
    $imuHeader = @{record='header';schema_version=1;port=$Port;baud=$Baud;started_utc=[DateTime]::UtcNow.ToString('o');mode='firmware-query';duration_requested_s=$Seconds;query_hex=$imuQueryHex}
    $imuWriter.WriteLine(($imuHeader | ConvertTo-Json -Compress))
    $imuWriter.Flush()
    $imuPort.Write($imuVersionQuery,0,$imuVersionQuery.Length)
    $imuTx = @{record='tx';elapsed_ns=[long]($imuClock.Elapsed.TotalMilliseconds * 1000000);hex=$imuQueryHex}
    $imuWriter.WriteLine(($imuTx | ConvertTo-Json -Compress))
    $imuWriter.Flush()
    Write-Output "One firmware-version request sent to $Port; receiving for $Seconds seconds. No settings changes."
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
    Write-Output "Firmware-query capture: $imuTotal received bytes -> $OutputPath"
} finally {
    if ($imuPort.IsOpen) { $imuPort.Close() }
    $imuPort.Dispose()
    if ($null -ne $imuWriter) { $imuWriter.Dispose() }
    elseif ($null -ne $imuFile) { $imuFile.Dispose() }
}
