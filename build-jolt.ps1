<# Builds JoltC.dll from source, because the ready-made one uses only SSE2 (its build never sets Jolt's USE_AVX2 and related options).
   Needs Visual Studio with C++, its Clang tools, and CMake on the PATH. .github/workflows/build-jolt.yml runs it; nothing in Package is changed.
   ./build-jolt.ps1 -Out dist   builds the Jolt version in Package/Native/VERSION.json (or -Jolt) into dist/<variant>/JoltC.dll
     avx2-clang  compiled with Clang: the fastest, and the one in Package (the default)
     avx2        compiled with MSVC
   Jolt comes from our fork, branch axle, merged here with the Jolt release that belongs to the C layer. A conflict stops the build
   and is resolved in the fork (see AXLEPHYSICS.md there). JoltC.pdb, for profiling, lands beside the library.
   Both need a CPU with AVX2, LZCNT, BMI, F16C and FMA (Intel since 2013, AMD since 2015). Older CPUs are not supported. #>
param([Parameter(Mandatory)][string]$Out, [string[]]$Variants = @('avx2-clang'), [string]$Jolt, [string]$Fork = 'https://github.com/scippo97sensibleproductions/JoltPhysics')
$ErrorActionPreference = 'Stop'
if (-not $Jolt) { $Jolt = (Get-Content "$PSScriptRoot/Package/Native/VERSION.json" -Raw | ConvertFrom-Json).jolt }
New-Item -ItemType Directory -Force $Out | Out-Null; $Out = (Resolve-Path $Out).Path
$work = Join-Path ([IO.Path]::GetTempPath()) "build-jolt-$([guid]::NewGuid().ToString('N'))"
function Invoke-Tool { $exe, $rest = $args; & $exe @rest | Out-Host; if ($LASTEXITCODE) { throw "$exe failed with exit code $LASTEXITCODE." } }
try {
    # The tag holds the C layer and, as a submodule, the Jolt commit that belongs to it.
    Invoke-Tool git clone --quiet -c core.autocrlf=false --depth 1 --branch "v$jolt" https://github.com/EvergineTeam/JoltPhysicsC $work
    $src = "$work/JoltPhysics"; $wanted = (git -C $work ls-tree HEAD JoltPhysics).Split()[2]
    Invoke-Tool git clone --quiet -c core.autocrlf=false --branch axle $Fork $src
    $forkCommit = git -C $src rev-parse HEAD
    Invoke-Tool git -C $src fetch --quiet https://github.com/jrouwe/JoltPhysics $wanted
    git -C $src -c user.name=AxlePhysics -c user.email=noreply@github.com merge --no-edit $wanted | Out-Host
    if ($LASTEXITCODE) {
        # The fork has none of Jolt's own workflows, so changes to those do not matter.
        $files = @(git -C $src diff --name-only --diff-filter=U | Where-Object { $_ -notlike '.github/*' })
        if ($files -or -not (Test-Path "$src/.git/MERGE_HEAD")) { throw "Jolt $Jolt (commit $wanted) does not merge into our fork by itself. Conflicts in:`n$(@($files | ForEach-Object { "- $_" }) -join "`n")" }
    }
    $simd = '-DUSE_SSE4_1=ON', '-DUSE_SSE4_2=ON', '-DUSE_AVX=ON', '-DUSE_AVX2=ON', '-DUSE_LZCNT=ON', '-DUSE_TZCNT=ON', '-DUSE_F16C=ON', '-DUSE_FMADD=ON'
    foreach ($variant in $Variants) {
        $clang = $variant -eq 'avx2-clang'
        # Like Jolt's own build: fast maths with MSVC only, because Clang cannot turn it off for the parts that must not have it.
        $flags = '/DWIN32 /D_WINDOWS /EHsc' + $(if ($clang) { '' } else { ' /MP /fp:fast' })
        $tool = if ($clang) { @('-T', 'ClangCL') } else { @() }
        Invoke-Tool cmake -S "$work/JoltC" -B "$work/$variant" -A x64 @tool @simd "-DCMAKE_CXX_FLAGS=$flags" `
            '-DCMAKE_CXX_FLAGS_RELEASE=/O2 /Oi /Ot /Gy /GS- /Z7 /DNDEBUG' '-DCMAKE_SHARED_LINKER_FLAGS_RELEASE=/INCREMENTAL:NO /DEBUG /OPT:REF /OPT:ICF /PDBALTPATH:JoltC.pdb' '-DCMAKE_INTERPROCEDURAL_OPTIMIZATION=ON' `
            '-DCMAKE_MSVC_RUNTIME_LIBRARY=MultiThreaded'
        Invoke-Tool cmake --build "$work/$variant" --config Release --target JoltC --parallel
        $dll = Get-ChildItem "$work/$variant" -Recurse -Filter JoltC.dll | Select-Object -First 1
        if (-not $dll) { throw "$variant built no JoltC.dll." }
        New-Item -ItemType Directory -Force "$Out/$variant" | Out-Null; Copy-Item $dll.FullName, ([IO.Path]::ChangeExtension($dll.FullName, 'pdb')) "$Out/$variant"
    }
    Copy-Item "$work/LICENSE*" $Out; Copy-Item "$work/JoltPhysics/LICENSE" "$Out/LICENSE-JoltPhysics"
    "JoltPhysicsC $(git -C $work rev-parse HEAD)", "JoltPhysics $wanted", "Fork $forkCommit" | Set-Content "$Out/SOURCE.txt"
}
finally { if (Test-Path $work) { Remove-Item $work -Recurse -Force -ErrorAction SilentlyContinue } }
