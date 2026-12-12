# Run in a Windows terminal. One writer owns the UART so heartbeats and
# operator commands cannot interleave inside a line.
$ErrorActionPreference = 'Stop'

function Start-MotorTerminal($Port) {
    $clock = [Diagnostics.Stopwatch]::StartNew()
    try {
        $Port.Open()
        $Port.WriteLine('terminal?')
        do {
            $reply = $Port.ReadLine().TrimEnd()
            if ($clock.ElapsedMilliseconds -gt 3000) { throw 'Firmware handshake timed out.' }
        } until ($reply -eq 'AKH70 terminal v1 ready')

        $Port.WriteLine('heartbeat')
        $lastBeat = $clock.ElapsedMilliseconds
        [Console]::WriteLine("Connected to $($Port.PortName). Type 2 or rpm 15, then Enter. Type stop to coast, or exit to close.")
        $line = ''
        $invalid = $false
        while ($true) {
            $now = $clock.ElapsedMilliseconds
            if ($now - $lastBeat -ge 500) { throw 'Terminal paused. Reopen it to start a new session.' }
            if ($now - $lastBeat -ge 100) {
                $Port.WriteLine('heartbeat')
                $lastBeat = $now
            }
            [Console]::Write($Port.ReadExisting())
            for ($i = 0; $i -lt 64 -and [Console]::KeyAvailable; $i++) {
                $key = [Console]::ReadKey($true)
                if ($key.Key -eq 'Enter') {
                    [Console]::WriteLine()
                    if ($invalid) { [Console]::WriteLine('Invalid or overlong command discarded.') }
                    elseif ($line.Trim() -eq 'exit') { return }
                    elseif ($line.Length) { $Port.WriteLine($line) }
                    $line = ''
                    $invalid = $false
                } elseif ($key.Key -eq 'Backspace' -and $line.Length -gt 0) {
                    $line = $line.Substring(0, $line.Length - 1)
                    [Console]::Write("`b `b")
                } elseif ($key.KeyChar -ge ' ' -and [int]$key.KeyChar -le 126) {
                    if ($line.Length -ge 39) { $invalid = $true; continue }
                    $line += $key.KeyChar
                    [Console]::Write($key.KeyChar)
                } elseif ([int]$key.KeyChar -gt 0) { $invalid = $true }
            }
            Start-Sleep -Milliseconds 10
        }
    } finally {
        if ($Port.IsOpen) {
            try { $Port.WriteLine('stop') } catch { } # Firmware also checks heartbeat loss.
        }
        $Port.Dispose()
    }
}

if ($MyInvocation.InvocationName -ne '.') {
    $ports = @(Get-CimInstance Win32_PnPEntity -Filter "PNPClass = 'Ports'" | Where-Object {
        $_.PNPDeviceID -like 'USB\VID_0483&PID_374E*' -and $_.Name -match '\(COM\d+\)'
    })
    if ($ports.Count -ne 1) { throw 'Connect one Nucleo ST-LINK V3 virtual COM port.' }
    $portName = [regex]::Match($ports[0].Name, '\((COM\d+)\)').Groups[1].Value
    $serial = [IO.Ports.SerialPort]::new($portName, 115200, 'None', 8, 'One')
    $serial.NewLine = "`n"
    $serial.ReadTimeout = 3000
    $serial.WriteTimeout = 100
    Start-MotorTerminal $serial
}
