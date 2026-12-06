param(
    [string]$Port = "COM7",
    [int]$DurationSeconds = 45,
    [Parameter(Mandatory = $true)]
    [string]$OutputPath
)

$serial = [System.IO.Ports.SerialPort]::new(
    $Port,
    115200,
    [System.IO.Ports.Parity]::None,
    8,
    [System.IO.Ports.StopBits]::One
)
$serial.ReadTimeout = 200
$serial.DtrEnable = $false
$serial.RtsEnable = $false

$writer = $null
try {
    $serial.Open()
    $writer = [System.IO.StreamWriter]::new($OutputPath, $false, [System.Text.UTF8Encoding]::new($false))
    $writer.AutoFlush = $true
    Write-Output "CAPTURE_READY $Port $DurationSeconds $OutputPath"

    $deadline = [DateTime]::UtcNow.AddSeconds($DurationSeconds)
    $buffer = ""
    $frameCount = 0
    while ([DateTime]::UtcNow -lt $deadline) {
        $chunk = $serial.ReadExisting()
        if ($chunk.Length -eq 0) {
            Start-Sleep -Milliseconds 10
            continue
        }

        $buffer += $chunk
        while (($endIndex = $buffer.IndexOf("#")) -ge 0) {
            $frame = $buffer.Substring(0, $endIndex + 1).Trim()
            $buffer = $buffer.Substring($endIndex + 1)
            if ($frame.StartsWith('$T,H10')) {
                $writer.WriteLine($frame)
                $frameCount++
                if (($frameCount % 10) -eq 0) {
                    Write-Output $frame
                }
            }
        }
    }

    Write-Output "CAPTURE_DONE frames=$frameCount"
}
finally {
    if ($writer -ne $null) {
        $writer.Dispose()
    }
    if ($serial.IsOpen) {
        $serial.Close()
    }
    $serial.Dispose()
}
