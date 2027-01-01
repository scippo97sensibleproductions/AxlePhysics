<# Tests every JoltC.dll that build-jolt.ps1 made and times it against the one in Package/Native.
   Writes <Builds>/REPORT.md; the shipped library is put back at the end. Throws when a build fails the engine tests. #>
param([Parameter(Mandatory)][string]$Builds, [int]$Rounds = 3)
$ErrorActionPreference = 'Stop'; $ProgressPreference = 'SilentlyContinue'
$Builds = (Resolve-Path $Builds).Path; $used = "$PSScriptRoot/Package/Native/win-x64/JoltC.dll"; $best = @{}; $failed = @()
New-Item -ItemType Directory -Force "$Builds/shipped" | Out-Null; Copy-Item $used "$Builds/shipped"
$names = @('shipped') + (Get-ChildItem $Builds -Directory | Where-Object Name -ne shipped).Name
$ends = @{}
try {
    foreach ($name in $names | Where-Object { $_ -ne 'shipped' }) {
        Copy-Item "$Builds/$name/JoltC.dll" $used -Force
        dotnet test "$PSScriptRoot/Tests/AxlePhysics.Tests.csproj" -c Release --nologo -v q --blame-hang-timeout 60s | Out-Host
        if ($LASTEXITCODE) { $failed += $name }
    }
    dotnet build "$PSScriptRoot/Benchmarks" -c Release --nologo -v q | Out-Host
    if ($LASTEXITCODE) { throw 'The benchmarks do not build.' }
    $bin = "$PSScriptRoot/Benchmarks/bin/Release/net10.0"
    # Rounds alternate between the builds, so a busy moment on the machine does not hit only one of them.
    for ($round = 0; $round -lt $Rounds; $round++) {
        foreach ($name in $names) {
            Copy-Item "$Builds/$name/JoltC.dll" "$bin/JoltC.dll" -Force
            foreach ($line in & "$bin/AxlePhysics.Benchmarks.exe" --steps 200) {
                if ($line -match 'mean height (\S+) m') { $ends[$key] = $Matches[1]; continue }
                if ($line -notmatch '^(\S+)\s+\d+\s+\d+\s+(\d+[.,]\d+)\s') { continue }
                $key = "$($Matches[1])|$name"; $ms = [double]::Parse($Matches[2].Replace(',', '.'), [cultureinfo]::InvariantCulture)
                if (-not $best.ContainsKey($key) -or $ms -lt $best[$key]) { $best[$key] = $ms }
            }
        }
    }
}
finally { Copy-Item "$Builds/shipped/JoltC.dll" $used -Force }
$scenes = $best.Keys | ForEach-Object { $_.Split('|')[0] } | Sort-Object -Unique
$table = @("Median ms per step, best of $Rounds rounds, on $((Get-CimInstance Win32_Processor | Select-Object -First 1).Name.Trim()), $([Environment]::ProcessorCount) threads.", '',
    "| scene | $($names -join ' | ') |", "|---|$('---|' * $names.Count)")
foreach ($scene in $scenes) {
    $cells = foreach ($name in $names) { if ($best.ContainsKey("$scene|$name")) { $best["$scene|$name"].ToString('0.000', [cultureinfo]::InvariantCulture) } else { '-' } }
    $table += "| $scene | $($cells -join ' | ') |"
}
$table += '', 'Mean height of the bodies at the end (m):', '', "| scene | $($names -join ' | ') |", "|---|$('---|' * $names.Count)"
foreach ($scene in $scenes | Where-Object { $ends.ContainsKey("$_|shipped") }) { $table += "| $scene | $(($names | ForEach-Object { $ends["$scene|$_"] }) -join ' | ') |" }
$table += '', $(if ($failed) { "FAILED the engine tests: $($failed -join ', ')" } else { 'All builds pass the engine tests.' })
$table | Set-Content "$Builds/REPORT.md"; $table
if ($failed) { throw "Failed the engine tests: $($failed -join ', ')" }
