# Copies every DLL a program needs (followed recursively) from the given folders into the program folder.
# Used by the Windows build to gather OpenCascade and its libraries (FreeType, FreeImage, ...) from conda-forge.
# Needs dumpbin.exe on PATH (any MSVC developer shell).
param(
  [Parameter(Mandatory = $true)] [string]   $Exe,
  [Parameter(Mandatory = $true)] [string[]] $SearchDirs,
  [Parameter(Mandatory = $true)] [string]   $Dest
)
$ErrorActionPreference = 'Stop'

$seen = @{}
$queue = New-Object System.Collections.Queue
$queue.Enqueue((Resolve-Path $Exe).Path)
# DLLs already in the destination (for example Qt, placed by windeployqt) are scanned too
Get-ChildItem -Path $Dest -Filter *.dll | ForEach-Object { $seen[$_.Name.ToLowerInvariant()] = $true; $queue.Enqueue($_.FullName) }

$copied = 0
while ($queue.Count -gt 0) {
  $file = $queue.Dequeue()
  $deps = & dumpbin /nologo /dependents $file |
    ForEach-Object { $_.Trim() } |
    Where-Object { $_ -match '^[\w\.\-\+]+\.dll$' }
  foreach ($dll in $deps) {
    $key = $dll.ToLowerInvariant()
    if ($seen.ContainsKey($key)) { continue }
    # Windows API sets and the universal C runtime come with Windows 10/11
    if ($key.StartsWith('api-ms-win-') -or $key.StartsWith('ext-ms-') -or $key -eq 'ucrtbase.dll') { $seen[$key] = $true; continue }
    $seen[$key] = $true
    foreach ($dir in $SearchDirs) {
      $src = Join-Path $dir $dll
      if (Test-Path $src) {
        Copy-Item $src (Join-Path $Dest $dll) -Force
        $queue.Enqueue($src)
        $copied++
        Write-Host "  + $dll"
        break
      }
    }
  }
}
Write-Host "copied $copied DLL(s) into $Dest"
