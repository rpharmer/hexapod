[CmdletBinding()]
param(
    [ValidateSet('Check','Connect','ApplyRoaming','RestoreRoaming')][string]$Mode='Check',
    [string]$AdapterName='Wi-Fi',
    [string]$Profile='VodafoneCD2D1A',
    [string]$Bssid='DA:D8:E5:CD:3D:2A',
    [string]$AllowedIpv4='192.168.1.15',
    [string]$HelperPath=(Join-Path $env:LOCALAPPDATA 'Hexapod\wifi-ap-build\wifi_ap_control.exe'),
    [string]$BackupPath=(Join-Path $env:LOCALAPPDATA 'Hexapod\wifi-roaming-backup.json'),
    [string]$ResultPath
)
$ErrorActionPreference='Stop'
$changed=$false
try {
    if (-not (Test-Path -LiteralPath $HelperPath -PathType Leaf)) { throw 'Build wifi_ap_control.exe first.' }
    $adapter=Get-NetAdapter -Name $AdapterName
    $guid=$adapter.InterfaceGuid.ToString().Trim('{}')
    $helperArgs=@('--interface-guid',$guid,'--profile',$Profile,'--bssid',$Bssid)
    $property=Get-NetAdapterAdvancedProperty -Name $AdapterName -RegistryKeyword 'RoamAggressiveness'
    $backup=$null
    if ($Mode -in @('ApplyRoaming','RestoreRoaming')) {
        $principal=[Security.Principal.WindowsPrincipal]::new([Security.Principal.WindowsIdentity]::GetCurrent())
        if (-not $principal.IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)) {
            throw 'Administrator rights required for roaming changes; check/connect need no elevation.'
        }
        if (Test-Path -LiteralPath $BackupPath) {
            $backup=Get-Content -LiteralPath $BackupPath -Raw | ConvertFrom-Json
            if ($backup.schema_version -ne 1 -or $backup.interface_guid -ne $guid -or
                @($backup.registry_values).Count -ne 1 -or "$($backup.registry_values[0])" -notmatch '^[0-4]$') {
                throw 'Backup is invalid or belongs to another adapter; no setting changed.'
            }
        } elseif ($Mode -eq 'RestoreRoaming') { throw 'No roaming backup exists.' }
        else {
            $backup=[pscustomobject]@{schema_version=1;interface_guid=$guid;adapter_name=$AdapterName;
                registry_keyword='RoamAggressiveness';registry_values=@($property.RegistryValue);
                display_value=$property.DisplayValue;created_utc=[DateTime]::UtcNow.ToString('o')}
            New-Item -ItemType Directory -Force -Path (Split-Path -Parent $BackupPath) | Out-Null
            $backup | ConvertTo-Json -Depth 4 | Set-Content -LiteralPath $BackupPath -Encoding UTF8
        }
        # Apply only from the reviewed main-hub association, not an arbitrary AP.
        if ($Mode -eq 'ApplyRoaming') {
            $initial=& $HelperPath @helperArgs | ConvertFrom-Json
            if ($LASTEXITCODE -ne 0 -or -not $initial.matched) { throw 'Connect to the main hub before reducing roaming.' }
        }
        $value=if ($Mode -eq 'ApplyRoaming') {'0'} else {"$($backup.registry_values[0])"}
        Set-NetAdapterAdvancedProperty -Name $AdapterName -RegistryKeyword 'RoamAggressiveness' -RegistryValue $value -NoRestart
        $changed=$true
        Restart-NetAdapter -Name $AdapterName -Confirm:$false
        Start-Sleep -Seconds 3
        $helperArgs+='--connect'
    } elseif ($Mode -eq 'Connect') { $helperArgs+='--connect' }
    $view=& $HelperPath @helperArgs | ConvertFrom-Json
    if ($LASTEXITCODE -ne 0 -or -not $view.matched) { throw 'Main-hub connection not verified; session must not start.' }
    $ips=@(Get-NetIPAddress -InterfaceAlias $AdapterName -AddressFamily IPv4 |
        Where-Object {$_.AddressState -eq 'Preferred'} | ForEach-Object {$_.IPAddress})
    if ($AllowedIpv4 -notin $ips) { throw 'Control-host IP changed; firewall remains fail closed. Do not start the robot session.' }
    $after=Get-NetAdapterAdvancedProperty -Name $AdapterName -RegistryKeyword 'RoamAggressiveness'
    if ($changed -and "$($after.RegistryValue[0])" -ne $value) { throw 'Roaming setting readback did not match.' }
    $result=[pscustomobject]@{schema_version=1;status='main_hub_verified';mode=$Mode;
        bssid=$view.bssid;ipv4=$ips;roaming_display=$after.DisplayValue;roaming_value=@($after.RegistryValue);
        roaming_changed=$changed;backup_path=$BackupPath;motor_commands_sent=$false}
    if ($ResultPath) { $result | ConvertTo-Json -Depth 4 | Set-Content -LiteralPath $ResultPath -Encoding UTF8 }
    $result | ConvertTo-Json -Depth 4
    exit 0
} catch {
    $reason=$_.Exception.Message
    $rollback='not_needed'
    if ($changed -and $backup) {
        try {
            Set-NetAdapterAdvancedProperty -Name $AdapterName -RegistryKeyword 'RoamAggressiveness' -RegistryValue "$($backup.registry_values[0])" -NoRestart
            Restart-NetAdapter -Name $AdapterName -Confirm:$false
            $rollback='previous_roaming_restored_connection_not_qualified'
        } catch { $rollback='failed_requires_operator' }
    }
    $result=[pscustomobject]@{schema_version=1;status='not_qualified';mode=$Mode;error=$reason;
        rollback=$rollback;motor_commands_sent=$false}
    if ($ResultPath) { $result | ConvertTo-Json -Depth 4 | Set-Content -LiteralPath $ResultPath -Encoding UTF8 }
    $result | ConvertTo-Json -Depth 4
    exit 1
}
