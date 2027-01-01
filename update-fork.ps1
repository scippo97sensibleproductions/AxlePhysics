<# Brings our Jolt fork up to the newest commit of Jolt's master that merges, builds, passes the engine tests and is not slower.
   The fork's own workflow runs it every week and pushes the result. It changes branch axle of the clone in -Fork and never pushes.
   ./update-fork.ps1 -Fork ../JoltPhysics     the clone needs its full history
   Prints key=value lines: moved, commit, and held=<the first commit that does not work> when it could not take the newest. Why goes to HELD.md in -Report. #>
param([Parameter(Mandatory)][string]$Fork, [string]$Upstream = 'https://github.com/jrouwe/JoltPhysics', [string]$Report = '.')
$ErrorActionPreference = 'Stop'; $here = $PSScriptRoot; $Fork = (Resolve-Path $Fork).Path; $dll = "$here/Package/Native/win-x64/JoltC.dll"
$temp = Join-Path ([IO.Path]::GetTempPath()) "update-fork-$([guid]::NewGuid().ToString('N'))"; New-Item -ItemType Directory $temp | Out-Null
function Invoke-Git { git -C $Fork -c user.name=AxlePhysics -c user.email=noreply@github.com @args }
function Join-Commit($commit) {
    # Returns nothing when it merges, otherwise why not. Our .github stays as it is: the fork does not run Jolt's own workflows.
    Invoke-Git reset -q --hard $start | Out-Null
    Invoke-Git merge -q --no-ff --no-commit $commit *> $null
    Invoke-Git rm -r -q -f --ignore-unmatch .github *> $null; Invoke-Git checkout $start -- .github
    $files = @(Invoke-Git diff --name-only --diff-filter=U)
    if ($files) { Invoke-Git reset -q --hard $start | Out-Null; return "It conflicts with our changes in:`n$(@($files | ForEach-Object { "- $_" }) -join "`n")" }
    Invoke-Git commit -q -m "Jolt $(Invoke-Git log -1 --format='%h %cs' $commit)" | Out-Null
    if ($LASTEXITCODE -or (Invoke-Git rev-parse 'HEAD^2') -ne $commit) { throw "Could not merge $commit." }
}
function Test-Commit($commit) {
    $why = Join-Commit $commit; if ($why) { return $why }
    Write-Host "Trying $commit"
    try {
        $out = "$temp/$commit"; & "$here/build-jolt.ps1" -Out $out -Fork $Fork | Out-Host
        Copy-Item "$out/avx2-clang/JoltC.dll" $dll -Force
        dotnet test "$here/Tests/AxlePhysics.Tests.csproj" -c Release --nologo -v q --blame-hang-timeout 60s | Out-Host
        if ($LASTEXITCODE) { return 'It fails our engine tests.' }
        Copy-Item "$temp/old" "$temp/new" -Recurse -Force; Copy-Item $dll "$temp/new/JoltC.dll" -Force
        & "$here/compare-speed.ps1" -Before "$temp/old" -After "$temp/new" | Out-Host
    }
    catch { return "$_" }
    finally { Copy-Item "$temp/JoltC.dll" $dll -Force }
}
# Halves the distance between a commit that works and one that does not. $good is an index into $list, -1 for where the fork is now.
function Find-Last([int]$good, [int]$bad, [scriptblock]$try) {
    while ($bad - $good -gt 1) { $middle = [int][Math]::Floor(($good + $bad) / 2); $w = & $try $list[$middle]; if ($w) { $bad = $middle; $script:why = $w } else { $good = $middle } }
    $good
}
try {
    Invoke-Git checkout -q axle; $start = Invoke-Git rev-parse HEAD
    Invoke-Git fetch -q $Upstream master; if ($LASTEXITCODE) { throw 'Cannot fetch Jolt.' }
    $list = @(Invoke-Git rev-list --reverse --first-parent FETCH_HEAD "^$start")
    if (-not $list) { 'moved=false'; return }
    Copy-Item $dll "$temp/JoltC.dll"
    dotnet build "$here/Benchmarks" -c Release -o "$temp/old" --nologo -v q | Out-Host; if ($LASTEXITCODE) { throw 'The benchmarks do not build.' }
    # Merging takes no time and building takes minutes, so first find the last commit that merges.
    $last = $list.Count - 1; $why = Join-Commit $list[$last]
    if ($why) { $last = Find-Last -1 $last { Join-Commit $args[0] } }
    if ($last -ge 0) { $w = Test-Commit $list[$last]; if ($w) { $why = $w; $last = Find-Last -1 $last { Test-Commit $args[0] } } }
    if ($last -lt 0) { Invoke-Git reset -q --hard $start; 'moved=false' }
    else { [void](Join-Commit $list[$last]); 'moved=true'; "commit=$($list[$last])" }
    if ($last -lt $list.Count - 1) {
        $held = $list[$last + 1]; "held=$held"
        "Jolt's commit $held is the first one our fork cannot take by itself: $(Invoke-Git log -1 --format=%s $held)`n`n$why`n`nAXLEPHYSICS.md tells how to merge it by hand. $($list.Count - $last - 1) commits wait." | Set-Content "$Report/HELD.md"
    }
}
finally { Remove-Item $temp -Recurse -Force -ErrorAction SilentlyContinue }
