param(
    [Parameter(Mandatory = $true)]
    [string]$InputPath
)

$rows = @(
    Get-Content -LiteralPath $InputPath | ForEach-Object {
        $parts = $_.TrimEnd('#').Split(',')
        if ($parts.Count -ge 15) {
            [pscustomobject]@{
                tick    = [int]$parts[2]
                seq     = [int]$parts[3]
                flags   = $parts[4]
                x       = [int]$parts[5] / 100.0
                raw     = [int]$parts[6] / 100.0
                v       = [int]$parts[7] / 100.0
                e       = [int]$parts[8] / 100.0
                i       = [int]$parts[9] / 100.0
                u       = [int]$parts[10] / 100.0
                motor   = [int]$parts[11] / 100.0
                drop    = [int]$parts[12]
                status  = $parts[13]
                mstatus = $parts[14]
            }
        }
    }
)

$armed = @($rows | Where-Object { $_.status -eq 'HOLD:0' })
if ($armed.Count -eq 0) {
    Write-Output "No HOLD:0 frames found."
    exit 2
}

$startTick = $armed[0].tick
$last50 = @($armed | Select-Object -Last 50)
$firstCenter = $armed |
    Where-Object { [math]::Abs($_.x) -le 0.50 } |
    Select-Object -First 1
$firstCross = $armed |
    Where-Object { $_.x -ge 0.0 } |
    Select-Object -First 1
$firstISaturated = $armed |
    Where-Object { [math]::Abs($_.i) -ge 2.50 } |
    Select-Object -First 1

$statusCounts = $rows.status |
    Group-Object |
    ForEach-Object { "$($_.Name):$($_.Count)" }

[pscustomobject]@{
    Frames         = $rows.Count
    ArmedFrames    = $armed.Count
    StartX_cm      = $armed[0].x
    MinX_cm        = ($armed.x | Measure-Object -Minimum).Minimum
    MaxX_cm        = ($armed.x | Measure-Object -Maximum).Maximum
    CenterEnter_ms = if ($firstCenter) { $firstCenter.tick - $startTick } else { "none" }
    ZeroCross_ms   = if ($firstCross) { $firstCross.tick - $startTick } else { "none" }
    ISaturated_ms  = if ($firstISaturated) { $firstISaturated.tick - $startTick } else { "none" }
    FinalX_avg_cm  = [math]::Round(($last50.x | Measure-Object -Average).Average, 3)
    FinalX_min_cm  = ($last50.x | Measure-Object -Minimum).Minimum
    FinalX_max_cm  = ($last50.x | Measure-Object -Maximum).Maximum
    FinalI_avg_deg = [math]::Round(($last50.i | Measure-Object -Average).Average, 3)
    FinalU_avg_deg = [math]::Round(($last50.u | Measure-Object -Average).Average, 3)
    Motor_avg_deg  = [math]::Round(($last50.motor | Measure-Object -Average).Average, 3)
    DropMax        = ($rows.drop | Measure-Object -Maximum).Maximum
    StatusCounts   = $statusCounts -join '; '
} | Format-List

$sampled = for ($index = 0; $index -lt $armed.Count; $index += 5) {
    $row = $armed[$index]
    [pscustomobject]@{
        dt_ms  = $row.tick - $startTick
        x_cm   = $row.x
        v_cm_s = $row.v
        e_cm   = $row.e
        i_deg  = $row.i
        u_deg  = $row.u
        mot_deg = $row.motor
        motor  = $row.mstatus
    }
}
$sampled | Format-Table -AutoSize
