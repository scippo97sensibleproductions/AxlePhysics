<# Lists compiled assemblies that still use types of Unity's own physics module. ./find_physx.ps1 -Folder <dlls> [-Skip <regex>] #>
param([Parameter(Mandatory)][string]$Folder, [string]$Skip = '^(Unity|UnityEngine|UnityEditor)\.')
$seen = @{}; $found = 0
foreach ($dll in Get-ChildItem $Folder -Filter *.dll -Recurse -File) {
    if ($dll.BaseName -match $Skip -or $seen[$dll.BaseName] -or $dll.FullName -match '\\(obj|ref)\\') { continue }; $seen[$dll.BaseName] = $true
    $pe = [Reflection.PortableExecutable.PEReader]::new([IO.File]::OpenRead($dll.FullName))
    try {
        if (-not $pe.HasMetadata) { continue }
        $md = [Reflection.Metadata.PEReaderExtensions]::GetMetadataReader($pe); $types = @()
        foreach ($h in $md.TypeReferences) {
            $t = $md.GetTypeReference($h); if ($t.ResolutionScope.Kind -ne 'AssemblyReference') { continue }
            $a = $md.GetAssemblyReference([Reflection.Metadata.AssemblyReferenceHandle]$t.ResolutionScope)
            if ($md.GetString($a.Name) -in 'UnityEngine.PhysicsModule', 'UnityEngine.VehiclesModule') { $types += $md.GetString($t.Name) }
        }
        if ($types) { $found++; "$($dll.BaseName): $(($types | Sort-Object -Unique) -join ', ')" }
    } finally { $pe.Dispose() }
}
"$($seen.Count) assemblies looked at, $found use Unity's physics"
