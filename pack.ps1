<# Builds com.axlephysics-<version>.tgz for "Install package from tarball" in the Package Manager:
   no git URL, no SHA-256 repo, no change to the user's global git config.
   Layout is the npm one Unity documents for tarballs: a top-level package/ folder.
   Usage: ./pack.ps1 [-Out <folder>]   (default: dist/) #>
param([string]$Out = 'dist')
$ErrorActionPreference = 'Stop'
$root = $PSScriptRoot

$pkg = Get-Content (Join-Path $root 'Package/package.json') -Raw | ConvertFrom-Json
$name = $pkg.name; $version = $pkg.version
if (-not $name -or -not $version) { throw 'pack: cannot read name and version from Package/package.json' }

$outDir = if ([IO.Path]::IsPathFullyQualified($Out)) { $Out } else { Join-Path $PWD $Out }
New-Item -ItemType Directory -Force $outDir | Out-Null
$outFile = Join-Path $outDir "$name-$version.tgz"
if (Test-Path $outFile) { Remove-Item $outFile }

$stage = Join-Path ([IO.Path]::GetTempPath()) "axlephysics-pack-$([guid]::NewGuid().ToString('N'))"
try {
    New-Item -ItemType Directory -Force (Join-Path $stage 'package') | Out-Null

    # Everything in Package that git tracks, except Documentation~ (it never ships).
    $tracked = @(git -C $root ls-files -- Package)
    if ($LASTEXITCODE) { throw 'pack: git ls-files failed' }
    foreach ($rel in $tracked) {
        if ($rel -like 'Package/Documentation~*') { continue }
        $dest = Join-Path $stage ($rel -replace '/', '\')
        New-Item -ItemType Directory -Force (Split-Path $dest) | Out-Null
        Copy-Item (Join-Path $root ($rel -replace '/', '\')) $dest -Force
    }

    # The repository README ships at the package root. It has no .meta in the repo, so one is made here
    # with a fixed guid (the md5 of "com.axlephysics/README.md"), stable across packs.
    $readme = Copy-Item (Join-Path $root 'README.md') (Join-Path $stage 'package/README.md') -PassThru
    $guid = '390877b0973617212c82f2aa7ec81a4d'
    [IO.File]::WriteAllText("$($readme.FullName).meta",
        "fileFormatVersion: 2`nguid: $guid`nTextScriptImporter:`n  externalObjects: {}`n  userData: `n  assetBundleName: `n  assetBundleVariant: `n", [Text.UTF8Encoding]::new($false))

    # Unity refuses assets without a .meta file inside an immutable package folder, which
    # then breaks compilation. Fail the pack instead of shipping a broken one.
    # Every shipped file and every folder inside the package needs its own .meta, and git must track it.
    $shipped = @($tracked | Where-Object { $_ -notlike 'Package/Documentation~*' -and $_ -notlike '*.meta' })
    $folders = @(foreach ($rel in $shipped) { for ($d = $rel -replace '/[^/]+$'; $d -ne 'Package'; $d = $d -replace '/[^/]+$') { $d } }) | Sort-Object -Unique
    $missing = @(@($shipped) + @($folders) | Where-Object { "$_.meta" -notin $tracked })
    if ($missing) {
        foreach ($rel in $missing) { Write-Host "pack: missing .meta for $rel" -ForegroundColor Red }
        throw 'pack: add the .meta files above and re-run'
    }

    # tar reads a drive-letter path as a remote host, so hand it a relative archive name from $outDir instead.
    $archive = Split-Path $outFile -Leaf
    Push-Location $outDir
    try {
        & tar -czf $archive -C $stage package
        if ($LASTEXITCODE) { throw 'pack: tar failed' }
        $entries = @(& tar -tzf $archive)
    }
    finally { Pop-Location }
    $size = (Get-Item $outFile).Length
    $sizeText = if ($size -ge 1MB) { '{0:N1} MB' -f ($size / 1MB) } else { '{0:N0} bytes' -f $size }
    Write-Host "$outFile"
    Write-Host "pack: $sizeText, $($entries.Count) entries"
}
finally {
    # Always remove the staging folder, and only that.
    if (Test-Path $stage) { Remove-Item $stage -Recurse -Force }
}
