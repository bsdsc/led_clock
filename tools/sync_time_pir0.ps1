param(
    [string]$Port = "COM10"
)

$ErrorActionPreference = "Stop"

$now = Get-Date -Format "yyyy-MM-dd HH:mm:ss"
$sp = New-Object System.IO.Ports.SerialPort
$sp.PortName = $Port
$sp.BaudRate = 9600
$sp.Parity = [System.IO.Ports.Parity]::None
$sp.DataBits = 8
$sp.StopBits = [System.IO.Ports.StopBits]::One
$sp.Handshake = [System.IO.Ports.Handshake]::None
$sp.ReadTimeout = 600
$sp.WriteTimeout = 600
$sp.DtrEnable = $true

try {
    $sp.Open()
    # Opening the port resets the Mega. The bootloader waits about 2 s,
    # then the sketch runs its 1.2 s boot test. Wait 4 s before sending.
    Start-Sleep -Milliseconds 4000
    $sp.ReadExisting() | Out-Null

    $sp.WriteLine("SYNC $now")
    Start-Sleep -Milliseconds 800
    $reply = $sp.ReadExisting()

    # Retry once if the first command was lost during boot.
    if ($reply -notmatch "Time set") {
        Start-Sleep -Milliseconds 700
        $now = Get-Date -Format "yyyy-MM-dd HH:mm:ss"
        $sp.WriteLine("SYNC $now")
        Start-Sleep -Milliseconds 800
        $reply = $sp.ReadExisting()
    }

    Write-Host "Port : $Port"
    Write-Host "Sent : SYNC $now"
    if ($reply.Trim().Length -gt 0) {
        Write-Host "Reply:"
        Write-Host $reply.Trim()
    } else {
        Write-Host "Reply: (none)"
    }

    # This copy also disables the PIR.  PIR 0 is stored in EEPROM by the sketch.
    Start-Sleep -Milliseconds 300
    $sp.WriteLine("PIR 0")
    Start-Sleep -Milliseconds 500
    $pirReply = $sp.ReadExisting()
    Write-Host "PIR  : PIR 0 sent (disable PIR)"
    if ($pirReply.Trim().Length -gt 0) {
        Write-Host "PIR reply:"
        Write-Host $pirReply.Trim()
    } else {
        Write-Host "PIR reply: (none)"
    }
}
catch {
    Write-Host "ERROR: $($_.Exception.Message)" -ForegroundColor Red
    Write-Host "Close the Arduino Serial Monitor first; only one program can open the port." -ForegroundColor Yellow
    exit 1
}
finally {
    if ($sp.IsOpen) { $sp.Close() }
    $sp.Dispose()
}
