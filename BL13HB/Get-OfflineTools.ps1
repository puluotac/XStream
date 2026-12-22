# Windows x64, PowerShell 5.1+. Run manually after reviewing the pinned manifest.
# No system installation, registry, persistent PATH, hardware or Git changes.
[CmdletBinding()]
param(
    [Parameter(Mandatory=$true)][string]$Cache,
    [Parameter(Mandatory=$true)][string]$Destination,
    [switch]$Download,
    [switch]$SkipCuda
)
$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest
$items = Get-Content (Join-Path $PSScriptRoot 'tools-manifest.json') -Raw -Encoding UTF8 | ConvertFrom-Json
$Cache = [IO.Path]::GetFullPath($Cache)
$Destination = [IO.Path]::GetFullPath($Destination)
if (Test-Path -LiteralPath $Destination) { throw 'Use a brand new destination directory.' }
if ($Destination.Length -gt 80) { throw 'Choose a shorter extraction path.' }
if ($SkipCuda) { $items = @($items | Where-Object { $_.name -notmatch '^(cuda_|libnvvm|libcufft)' }) }
if ($Download) { [void][IO.Directory]::CreateDirectory($Cache) }
function Test-PackageFile($file, $item) {
    if (-not [IO.File]::Exists($file)) { return $false }
    if ((Get-Item -LiteralPath $file).Length -ne $item.bytes) { return $false }
    return (Get-FileHash -Algorithm SHA256 -LiteralPath $file).Hash -eq $item.sha256
}
function Receive-Package($item) {
    if ($item.name -notmatch '^[0-9a-zA-Z_-][.a-zA-Z0-9_-]*$' -or $item.sha256 -notmatch '^[a-fA-F0-9]{64}$') { throw 'Check manifest format.' }
    $file = Join-Path $Cache $item.name
    if (Test-PackageFile $file $item) { Write-Host "Verified $($item.name)"; return }
    if (-not $Download) { throw "Missing or mismatched $file. Use -Download only if authorized to fetch packages." }
    if (Test-Path -LiteralPath $file) { throw "Hash mismatch. Preserve and review $file before retrying." }
    $urls = @($item.url)
    if ($item.PSObject.Properties.Name -contains 'mirror') { $urls += $item.mirror }
    $tmp = "$file.partial"
    $curl = Join-Path $env:SystemRoot 'System32\curl.exe'
    foreach ($url in $urls) {
        if ($url -notmatch '^https://(developer\.download\.nvidia\.com|github\.com|www\.7-zip\.org|download\.qt\.io|mirrors\.tuna\.tsinghua\.edu\.cn)/') { throw 'Unexpected download host.' }
        if (Test-PackageFile $tmp $item) { break }
        Write-Host "Fetching $($item.name)"
        & $curl --fail --silent --show-error --location --proto '=https' --proto-redir '=https' --retry 3 --connect-timeout 25 --max-time 1800 --continue-at '-' --output $tmp $url
        if ($LASTEXITCODE -eq 0 -and (Test-PackageFile $tmp $item)) { break }
    }
    if (-not (Test-PackageFile $tmp $item)) { throw "Incomplete or unverified download: $tmp. Retry to resume, or inspect the partial file." }
    [IO.File]::Move($tmp,$file)
}
foreach ($item in $items) { Receive-Package $item }
$seven = Join-Path $Cache '7zr.exe'
$qt = Join-Path $Destination 'Qt\6.10.1\msvc2022_64'
[void][IO.Directory]::CreateDirectory($qt)
Add-Type -AssemblyName System.IO.Compression.FileSystem
foreach ($item in $items) {
    $file = Join-Path $Cache $item.name
    Write-Host "Extracting $($item.name)"
    if ($item.name -eq '7zr.exe') { continue }
    if ($item.name -like 'qt*.7z') {
        & $seven x $file "-o$qt" -y -bso0
        if ($LASTEXITCODE -ne 0) { throw "Extraction failed: $file" }
    } elseif ($item.name -like 'opencv-*.exe') {
        # Read only the self-extracting archive. No OpenCV installer is launched.
        & $seven x $file "-o$Destination" 'opencv\build\*' 'opencv\LICENSE*' -y -bso0
        if ($LASTEXITCODE -ne 0) { throw 'OpenCV extraction failed' }
    } elseif ($item.name -eq 'ninja.zip') {
        [IO.Compression.ZipFile]::ExtractToDirectory($file,(Join-Path $Destination 'Ninja'))
    } elseif ($item.name -eq 'cmake.zip') {
        $unpack = Join-Path $Destination '_cmake'
        [IO.Compression.ZipFile]::ExtractToDirectory($file,$unpack)
        [IO.Directory]::Move((Join-Path $unpack 'cmake-4.2.1-windows-x86_64'),(Join-Path $Destination 'CMake'))
    } elseif ($item.name -match '^(cuda_|libnvvm|libcufft).*\.zip$') {
        $cuda = Join-Path $Destination 'CUDA'
        $archive = [IO.Compression.ZipFile]::OpenRead($file)
        try {
            foreach ($entry in $archive.Entries) {
                if (-not $entry.Name) { continue }
                $name = ($entry.FullName -split '/',2)[1]
                if ($name -notmatch '/') { $name = "licenses/$($item.name)/$name" }
                $dest = [IO.Path]::GetFullPath([IO.Path]::Combine($cuda,$name))
                if (-not $dest.StartsWith(($cuda+'\'),[StringComparison]::OrdinalIgnoreCase)) { throw 'Bad archive path' }
                [void][IO.Directory]::CreateDirectory([IO.Path]::GetDirectoryName($dest))
                if (Test-Path -LiteralPath $dest) { throw "Duplicate entry $dest" }
                [IO.Compression.ZipFileExtensions]::ExtractToFile($entry,$dest)
            }
        } finally { $archive.Dispose() }
    } else { throw "Unknown tool: $file" }
}
$conf = Join-Path $qt 'bin\qt.conf'
if (-not (Test-Path -LiteralPath $conf)) { @('[Paths]','Prefix=..') | Set-Content -LiteralPath $conf -Encoding Ascii }
$required = @('Ninja\ninja.exe','CMake\bin\cmake.exe','OpenCV\build\OpenCVConfig.cmake','Qt\6.10.1\msvc2022_64\plugins\platforms\qoffscreen.dll')
if (-not $SkipCuda) { $required += @('CUDA\bin\nvcc.exe','CUDA\bin\x64\cufft64_12.dll','CUDA\lib\x64\cufft.lib') }
foreach ($part in $required) { if (-not [IO.File]::Exists([IO.Path]::Combine($Destination,$part))) { throw "Missing $part" } }
Write-Host "Ready in $Destination"
