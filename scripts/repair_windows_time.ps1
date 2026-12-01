<#
.SYNOPSIS
  Inspect, repair, or restore the Windows time-service settings used by the
  off-robot Hexapod control host. Run -Apply/-RestoreFrom in elevated PowerShell.

.DESCRIPTION
  The repair replaces long SpecialPollInterval polling (NTP peer flag 0x9)
  with 64-second bounded polling (flag 0x8). It backs up the exact prior
  registry values before changing the system-wide Windows clock service.
  It never starts robot software or sends robot commands.
#>
[CmdletBinding(DefaultParameterSetName = 'Inspect')]
param(
    [Parameter(ParameterSetName = 'Apply')][switch]$Apply,
    [Parameter(ParameterSetName = 'Restore', Mandatory = $true)][string]$RestoreFrom
)

$ErrorActionPreference = 'Stop'
$configPath = 'HKLM:\SYSTEM\CurrentControlSet\Services\W32Time\Config'
$clientPath = 'HKLM:\SYSTEM\CurrentControlSet\Services\W32Time\TimeProviders\NtpClient'
$parametersPath = 'HKLM:\SYSTEM\CurrentControlSet\Services\W32Time\Parameters'

function Get-TimeSettings {
    $config = Get-ItemProperty -Path $configPath
    $client = Get-ItemProperty -Path $clientPath
    $parameters = Get-ItemProperty -Path $parametersPath
    [pscustomobject]@{
        NtpServer = [string]$parameters.NtpServer
        Type = [string]$parameters.Type
        MinPollInterval = [int]$config.MinPollInterval
        MaxPollInterval = [int]$config.MaxPollInterval
        UpdateInterval = [int]$config.UpdateInterval
        FrequencyCorrectRate = [int]$config.FrequencyCorrectRate
        SpecialPollInterval = [int]$client.SpecialPollInterval
        MaxAllowedPhaseOffset = [int]$config.MaxAllowedPhaseOffset
    }
}

function Assert-Administrator {
    $identity = [Security.Principal.WindowsIdentity]::GetCurrent()
    $principal = [Security.Principal.WindowsPrincipal]::new($identity)
    if (-not $principal.IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)) {
        throw 'Apply and restore require an elevated PowerShell window.'
    }
}

function Invoke-W32Time([string[]]$Arguments) {
    & w32tm @Arguments
    if ($LASTEXITCODE -ne 0) {
        throw "w32tm failed with exit code $LASTEXITCODE"
    }
}

function Restart-TimeService {
    Restart-Service -Name W32Time -Force
    (Get-Service -Name W32Time).WaitForStatus('Running', [TimeSpan]::FromSeconds(15))
    Start-Sleep -Seconds 2
    Invoke-W32Time @('/resync', '/rediscover')
}

if ($PSCmdlet.ParameterSetName -eq 'Inspect') {
    Get-TimeSettings | Format-List
    & w32tm /query /status
    return
}

Assert-Administrator
if ($PSCmdlet.ParameterSetName -eq 'Restore') {
    $saved = Get-Content -LiteralPath $RestoreFrom -Raw | ConvertFrom-Json
    $required = @('NtpServer', 'Type', 'MinPollInterval', 'MaxPollInterval',
                  'UpdateInterval', 'FrequencyCorrectRate',
                  'SpecialPollInterval', 'MaxAllowedPhaseOffset')
    foreach ($name in $required) {
        if ($null -eq $saved.PSObject.Properties[$name]) {
            throw "Backup is missing $name."
        }
    }
    if (-not $saved.NtpServer -or -not $saved.Type) {
        throw 'Backup is missing Windows time settings.'
    }
    Set-ItemProperty -Path $parametersPath -Name NtpServer -Value ([string]$saved.NtpServer)
    Set-ItemProperty -Path $parametersPath -Name Type -Value ([string]$saved.Type)
    foreach ($name in 'MinPollInterval', 'MaxPollInterval', 'UpdateInterval',
                       'FrequencyCorrectRate', 'MaxAllowedPhaseOffset') {
        Set-ItemProperty -Path $configPath -Name $name -Value ([int]$saved.$name)
    }
    Set-ItemProperty -Path $clientPath -Name SpecialPollInterval -Value ([int]$saved.SpecialPollInterval)
    Invoke-W32Time @('/config', '/update')
    Restart-TimeService
    Write-Output "Restored Windows time settings from $RestoreFrom"
    Get-TimeSettings | Format-List
    return
}

$backupDirectory = Join-Path $env:ProgramData 'Hexapod\clock-backups'
New-Item -ItemType Directory -Path $backupDirectory -Force | Out-Null
$backupPath = Join-Path $backupDirectory ("w32time-{0}.json" -f (Get-Date -Format 'yyyyMMdd-HHmmss'))
Get-TimeSettings | ConvertTo-Json -Depth 3 | Set-Content -LiteralPath $backupPath -Encoding UTF8
Write-Output "Saved previous settings to $backupPath"

# Microsoft documents 0x9 / long SpecialPollInterval as a failure mode on
# workgroup clients. 0x8 uses MinPollInterval/MaxPollInterval instead.
Invoke-W32Time @('/config', '/manualpeerlist:time.windows.com,0x8 time.cloudflare.com,0x8',
                 '/syncfromflags:manual', '/update')
Set-ItemProperty -Path $configPath -Name MinPollInterval -Value 6
Set-ItemProperty -Path $configPath -Name MaxPollInterval -Value 6
Set-ItemProperty -Path $configPath -Name UpdateInterval -Value 100
Set-ItemProperty -Path $configPath -Name FrequencyCorrectRate -Value 2
Set-ItemProperty -Path $clientPath -Name SpecialPollInterval -Value 64
Invoke-W32Time @('/config', '/update')
Restart-TimeService
Write-Output 'Configured 64-second Windows time polling. Verify measured offset before robot use.'
Get-TimeSettings | Format-List
& w32tm /query /status
