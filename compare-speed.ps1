<# Times two builds of Benchmarks against each other and throws when the second is slower. auto-update.ps1 uses it, so that no update costs speed.
   ./compare-speed.ps1 -Before old/bin -After new/bin
   A scene counts as slower from 15% and 0.05 ms on, all scenes together from 5% on: below that, a shared build machine only shows its own noise. #>
param([Parameter(Mandatory)][string]$Before, [Parameter(Mandatory)][string]$After, [int]$Rounds = 4)
$ErrorActionPreference = 'Stop'; $inv = [cultureinfo]::InvariantCulture; $best = @{ $Before = @{}; $After = @{} }
function Measure-Both {
    for ($round = 0; $round -lt $Rounds; $round++) {
        foreach ($bin in $(if ($round % 2) { $After, $Before } else { $Before, $After })) {
            foreach ($line in & "$bin/AxlePhysics.Benchmarks.exe" --steps 200) {
                if ($line -notmatch '^(\S+)\s+\d+\s+\d+\s+(\d+[.,]\d+)\s') { continue }
                $scene = $Matches[1]; $ms = [double]::Parse($Matches[2].Replace(',', '.'), $inv)
                if (-not $best[$bin].ContainsKey($scene) -or $ms -lt $best[$bin][$scene]) { $best[$bin][$scene] = $ms }
            }
            if ($LASTEXITCODE) { throw "The benchmarks in $bin failed with exit code $LASTEXITCODE." }
        }
    }
}
function Get-Slower {
    $scenes = @($best[$Before].Keys | Where-Object { $best[$After].ContainsKey($_) } | Sort-Object)
    if (-not $scenes -or $scenes.Count -lt $best[$Before].Count) { throw 'Some scenes gave no time.' }
    $sum = 0.0; $script:table = '| scene | before | after |', '|---|---|---|'
    foreach ($s in $scenes) {
        $b = $best[$Before][$s]; $a = $best[$After][$s]; $sum += [Math]::Log($a / $b); $script:table += "| $s | $($b.ToString('0.000', $inv)) | $($a.ToString('0.000', $inv)) |"
        if ($a -gt $b * 1.15 -and $a - $b -gt 0.05) { $s }
    }
    if ([Math]::Exp($sum / $scenes.Count) -gt 1.05) { 'all scenes together' }
}
Measure-Both
# Measured up to five times more before it is believed: the best of all rounds counts, so noise disappears and a real loss stays.
for ($again = 0; $again -lt 5 -and (Get-Slower); $again++) { Measure-Both }
$slower = @(Get-Slower); $table
if ($slower) { throw "Slower than before: $($slower -join ', ').`n$($table -join "`n")" }
