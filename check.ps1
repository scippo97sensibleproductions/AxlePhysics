<# Builds and tests one slice alone: the staged library plus only the files you name, in a private temp folder.
   ./check.ps1 -Slice rays -Files Package/Core/Queries/RayQueries.cs,Tests/RayQueriesTests.cs -Filter RayQueriesTests
   -Unity compiles the Unity layer instead, as for the Editor and as for a player.
   -UnityTests runs the Unity layer's tests on the stand-in for Unity in FakeUnity. #>
param([Parameter(Mandatory)][string]$Slice, [string[]]$Files = @(), [string]$Filter = '', [switch]$Unity, [switch]$UnityTests)
$ErrorActionPreference = 'Stop'; $src = $PSScriptRoot; $dst = Join-Path ([IO.Path]::GetTempPath()) "axlephysics-check\$Slice"
$Files = @($Files | ForEach-Object { $_ -split ',' } | Where-Object { $_ } | ForEach-Object { $_.Replace('\', '/') })
$base = @(git -C $src ls-files -- .); if (-not $base) { throw 'The library is not in git yet.' }
New-Item -ItemType Directory -Force $dst | Out-Null
# At most three checks build at a time on one computer; the others wait here. Windows frees the place of a check that was killed.
$places = [Threading.Mutex[]]@(1..3 | ForEach-Object { [Threading.Mutex]::new($false, "AxlePhysicsCheck$_") }); $place = -1
while ($place -lt 0) {
    try { $got = [Threading.WaitHandle]::WaitAny($places, 20000); if ($got -ne [Threading.WaitHandle]::WaitTimeout) { $place = $got } else { 'Waiting for a free place to build...' } }
    catch [Threading.AbandonedMutexException] { $place = $_.Exception.MutexIndex }
}
foreach ($old in Get-ChildItem "$dst\Package", "$dst\Core", "$dst\Tests", "$dst\Unity", "$dst\UnityTests", "$dst\FakeUnity" -Filter *.cs -Recurse -File -ErrorAction SilentlyContinue) { if ($old.FullName -notmatch '\\obj\\') { Remove-Item $old.FullName } }
# The base comes from git's staged versions, so half-finished edits of other people never reach this check.
Push-Location $src
try { $up = git rev-parse --show-prefix; git checkout-index -f --prefix="$($dst.Replace('\', '/'))/staged/" -- @base; if ($LASTEXITCODE) { throw 'git could not write the staged files.' } } finally { Pop-Location }
Copy-Item "$dst\staged\$up*" $dst -Recurse -Force; Remove-Item "$dst\staged" -Recurse -Force
foreach ($f in $Files) { if (-not (Test-Path "$src\$f")) { throw "Missing file: $f" }; $to = Join-Path $dst $f; New-Item -ItemType Directory -Force (Split-Path $to) | Out-Null; Copy-Item "$src\$f" $to -Force }
if ($Unity) {
    foreach ($player in 'false', 'true') { & dotnet build "$dst\UnityCompile\AxlePhysics.Unity.csproj" --nologo -v q -m:2 "-p:AsPlayer=$player"; if ($LASTEXITCODE) { "FAILED (AsPlayer=$player)"; exit 1 } }
    'Unity layer compiles for Editor and player.'; exit 0
}
$project = if ($UnityTests) { 'UnityTests\AxlePhysics.Unity.Tests.csproj' } else { 'Tests\AxlePhysics.Tests.csproj' }
$a = @('test', "$dst\$project", '--nologo', '-v', 'q', '-m:2', '--blame-hang-timeout', '60s'); if ($Filter) { $a += '--filter', "FullyQualifiedName~$Filter" }
& dotnet @a; exit $LASTEXITCODE
