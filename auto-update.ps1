<# Takes the newest Jolt and the newest commit of our Jolt fork, if either is new, and prepares a release. .github/workflows/jolt-update.yml runs it every day.
   It changes files but never commits. update-jolt.ps1 throws when the engine does not build or pass its tests with the new version,
   compare-speed.ps1 when it is slower than before.
   Prints key=value lines: changed, version, jolt, release. "release" is false while there is code nobody has released yet,
   so an automatic release never ships unfinished work. #>
param([string]$Version)
$ErrorActionPreference = 'Stop'; $here = $PSScriptRoot
$stampFile = "$here/Package/Native/VERSION.json"; $manifest = "$here/Package/package.json"; $log = "$here/Package/CHANGELOG.md"
$old = Get-Content $stampFile -Raw | ConvertFrom-Json
if (-not $Version) {
    $all = (Invoke-RestMethod 'https://api.nuget.org/v3-flatcontainer/evergine.bindings.joltphysics/index.json').versions
    $Version = $all | Where-Object { $_ -match '^\d+(\.\d+){1,3}$' } | Sort-Object { [version]$_ } | Select-Object -Last 1
}
$fork = "$(git ls-remote https://github.com/scippo97sensibleproductions/JoltPhysics refs/heads/axle)".Split()[0]
if ($fork -notmatch '^[0-9a-f]{40}$') { throw 'The Jolt fork has no branch axle.' }
if ([version]$Version -le [version]$old.package) {
    if ($fork -eq $old.fork) { 'changed=false'; return }
    $Version = $old.package
}

$text = Get-Content $manifest -Raw; $was = ($text | ConvertFrom-Json).version
git -C $here rev-parse -q --verify "refs/tags/v$was" *> $null; $released = $LASTEXITCODE -eq 0
if ($released) { git -C $here diff --quiet "v$was" HEAD -- Package ':!Package/Documentation~'; $released = $LASTEXITCODE -eq 0 }

$bins = Join-Path ([IO.Path]::GetTempPath()) "axlephysics-speed-$([guid]::NewGuid().ToString('N'))"
function Build-Benchmarks($to) { dotnet build "$here/Benchmarks" -c Release -o "$bins/$to" --nologo -v q | Out-Host; if ($LASTEXITCODE) { throw 'The benchmarks do not build.' } }
Build-Benchmarks old
& "$here/update-jolt.ps1" -Version $Version | Out-Host
Build-Benchmarks new
& "$here/compare-speed.ps1" -Before "$bins/old" -After "$bins/new" | Out-Host
$new = Get-Content $stampFile -Raw | ConvertFrom-Json
foreach ($doc in "$here/README.md", "$here/Package/Documentation~/guide.md", "$here/Package/Documentation~/architecture.md") {
    if (-not (Test-Path $doc)) { continue }
    [IO.File]::WriteAllText($doc, [IO.File]::ReadAllText($doc).Replace("$($old.jolt)", "$($new.jolt)"))
}
$next = $was; $line = "- Jolt $($new.jolt) with the changes of our fork ($($new.fork.Substring(0, 8))), from binding $($new.package) (was $($old.jolt), $($old.package)). The engine tests pass and it is not slower."
$notes = [IO.File]::ReadAllText($log)
if ($released) {
    $v = [version]$was; $next = "$($v.Major).$($v.Minor).$($v.Build + 1)"
    [IO.File]::WriteAllText($manifest, $text.Replace("`"version`": `"$was`"", "`"version`": `"$next`""))
    [IO.File]::WriteAllText("$here/README.md", [IO.File]::ReadAllText("$here/README.md").Replace("#v$was", "#v$next").Replace("version $was", "version $next"))
    $notes = $notes.Replace("## $was`n", "## $next`n`n$line`n`n## $was`n")
}
else { $notes = $notes.Replace("## Unreleased`n", "## Unreleased`n`n$line`n") }
if (-not $notes.Contains($line)) { throw 'CHANGELOG.md has no heading to add the update under.' }
[IO.File]::WriteAllText($log, $notes)
'changed=true'; "version=$next"; "jolt=$($new.jolt)"; "release=$("$released".ToLower())"
