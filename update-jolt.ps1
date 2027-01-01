<# Updates Jolt: fetches a binding release, runs all our tests against it in a temp copy, and replaces Package/Native only if they pass.
   The C# files come from that release. Its own JoltC.dll uses only SSE2, so build-jolt.ps1 builds the same version with AVX2 from our Jolt fork; see there for what it needs.
   -Library <folder> takes a build made before instead, such as an unpacked "Jolt test build" release: the folder with SOURCE.txt and avx2-clang.
   ./update-jolt.ps1 -List                        shows the newest releases and the one in use
   ./update-jolt.ps1 -Version 2026.12.13.47 -Try  tests it, changes nothing
   ./update-jolt.ps1 -Version 2026.12.13.47       tests it and installs it #>
param([string]$Version, [switch]$List, [switch]$Try, [string]$Library)
$ErrorActionPreference = 'Stop'; $ProgressPreference = 'SilentlyContinue'
$here = $PSScriptRoot; $id = 'evergine.bindings.joltphysics'; $feed = "https://api.nuget.org/v3-flatcontainer/$id"
if ($List) {
    (Invoke-RestMethod "$feed/index.json").versions | Select-Object -Last 8
    if (Test-Path "$here\Package\Native\VERSION.json") { "In use: $((Get-Content "$here\Package\Native\VERSION.json" -Raw | ConvertFrom-Json).package)" }
    return
}
if ($Version -notmatch '^\d+(\.\d+){1,3}$') { throw 'Pass -Version (see -List).' }
$work = Join-Path ([IO.Path]::GetTempPath()) "axlephysics-update\$([guid]::NewGuid().ToString('N'))"
$new = "$work\lib\Package\Native"
try {
    New-Item -ItemType Directory -Force "$work\pkg", "$work\lib" | Out-Null
    Invoke-WebRequest "$feed/$Version/$id.$Version.nupkg" -OutFile "$work\pkg.zip"
    Expand-Archive "$work\pkg.zip" "$work\pkg"
    # The package names the commit it was built from, so source and DLL always belong together.
    $commit = ([xml](Get-Content "$work\pkg\*.nuspec" -Raw)).package.metadata.repository.commit
    if ($commit -notmatch '^[0-9a-f]{40}$') { throw "Package $Version does not name its source commit." }

    foreach ($f in git -C $here ls-files -- . ':!Package/Native') {
        if (-not (Test-Path "$here\$f")) { continue }
        New-Item -ItemType Directory -Force (Split-Path "$work\lib\$f") | Out-Null; Copy-Item "$here\$f" "$work\lib\$f"
    }
    New-Item -ItemType Directory -Force "$new\win-x64" | Out-Null
    $raw = "https://raw.githubusercontent.com/EvergineTeam/JoltPhysics.NET/$commit"; $src = "$raw/Evergine.Bindings.JoltPhysics"
    Invoke-WebRequest "$raw/LICENSE" -OutFile "$new\LICENSE"
    foreach ($f in 'Constants', 'Delegates', 'Enums', 'Functions', 'Structs') { Invoke-WebRequest "$src/Generated/$f.cs" -OutFile "$new\$f.cs" }
    foreach ($f in 'Mat44.Manual', 'Native') { Invoke-WebRequest "$src/$f.cs" -OutFile "$new\$f.cs" }
    $jolt = [regex]::Match((Get-Content "$new\Constants.cs" -Raw), 'JOLT_VERSION = "([^"]+)"').Groups[1].Value
    if (-not $Library) { $Library = "$work\built"; & "$here\build-jolt.ps1" -Out $Library -Variants avx2-clang -Jolt $jolt }
    Copy-Item "$Library\avx2-clang\JoltC.dll" "$new\win-x64"
    $fork = [regex]::Match((Get-Content "$Library\SOURCE.txt" -Raw), 'Fork ([0-9a-f]{40})').Groups[1].Value
    if (-not $fork) { throw "$Library\SOURCE.txt does not name the commit of our fork." }
    [ordered]@{ package = $Version; jolt = $jolt; commit = $commit; fork = $fork; dllSha256 = (Get-FileHash "$new\win-x64\JoltC.dll").Hash.ToLower() } |
        ConvertTo-Json | Set-Content "$new\VERSION.json"

    & dotnet test "$work\lib\Tests\AxlePhysics.Tests.csproj" --nologo -v q -m:2 --blame-hang-timeout 60s
    if ($LASTEXITCODE -ne 0) { throw "Jolt $jolt (package $Version) failed our build or tests. Package/Native was not changed." }
    if ($Try) { "Jolt $jolt (package $Version) passes. Nothing was changed."; return }
    Copy-Item "$new\*" "$here\Package\Native" -Recurse -Force
    "Installed Jolt $jolt (package $Version). Review the change with: git diff --stat -- Package/Native"
}
finally { if (Test-Path $work) { Remove-Item $work -Recurse -Force -ErrorAction SilentlyContinue } }
