$ErrorActionPreference = 'Stop'
$deliveryRoot = Join-Path (Split-Path -Parent $PSScriptRoot) 'deliveries'
$archiveStem = 'industrial_cppflow_v5_20261209'
$archivePath = Join-Path $deliveryRoot ($archiveStem + '.tgz')
$manifestPath = Join-Path $deliveryRoot ($archiveStem + '.manifest.json')
$serverReceipt = Get-Content -Raw -LiteralPath (Join-Path $deliveryRoot ($archiveStem + '.verification.json')) | ConvertFrom-Json
$manifest = Get-Content -Raw -LiteralPath $manifestPath | ConvertFrom-Json
$archiveDigest = (Get-FileHash -Algorithm SHA256 -LiteralPath $archivePath).Hash.ToLowerInvariant()
if ($archiveDigest -ne $serverReceipt.archive_sha256) { throw 'Archive SHA256 differs from server' }
if ((Get-FileHash -Algorithm SHA256 -LiteralPath $manifestPath).Hash.ToLowerInvariant() -ne $serverReceipt.manifest_sha256) { throw 'Manifest SHA256 differs from server' }
$snapshotPath = Join-Path $deliveryRoot 'v5_snapshot_20261209'
if (Test-Path -LiteralPath $snapshotPath) { throw 'Snapshot already exists; preserve it and inspect before retrying' }
$allowed = [System.Collections.Generic.HashSet[string]]::new([System.StringComparer]::OrdinalIgnoreCase)
$snapshotPrefix = [System.IO.Path]::GetFullPath($snapshotPath) + [System.IO.Path]::DirectorySeparatorChar
foreach ($entry in $manifest.files) {
    if (-not $allowed.Add([string]$entry.path)) { throw ('Duplicate or case-colliding entry: ' + $entry.path) }
    $resolved = [System.IO.Path]::GetFullPath((Join-Path $snapshotPath $entry.path))
    if (-not $resolved.StartsWith($snapshotPrefix, [System.StringComparison]::OrdinalIgnoreCase)) { throw ('Unsafe archive path: ' + $entry.path) }
}
$null = $allowed.Add('deliveries/' + $archiveStem + '.manifest.json')
$tarPath = 'C:\Windows\System32\tar.exe'
$members = & $tarPath -tzf $archivePath
if ($LASTEXITCODE -ne 0) { throw 'Could not list archive' }
if ($members.Count -ne $allowed.Count) { throw 'Archive member count mismatch' }
foreach ($member in $members) { if (-not $allowed.Contains($member)) { throw ('Unexpected member: ' + $member) } }
$null = New-Item -ItemType Directory -Path $snapshotPath
& $tarPath -xzf $archivePath -C $snapshotPath
if ($LASTEXITCODE -ne 0) { throw 'Archive extraction failed' }
$checked = 0
$verifiedBytes = [long]0
foreach ($entry in $manifest.files) {
    $filePath = Join-Path $snapshotPath $entry.path
    $file = Get-Item -LiteralPath $filePath
    if ($file.Length -ne $entry.bytes) { throw ('File size mismatch: ' + $entry.path) }
    if ((Get-FileHash -Algorithm SHA256 -LiteralPath $filePath).Hash.ToLowerInvariant() -ne $entry.sha256) { throw ('File hash mismatch: ' + $entry.path) }
    $checked++
    $verifiedBytes += $file.Length
    if ($checked % 5000 -eq 0) { Write-Output ('Verified files: ' + $checked) }
}
if ($checked -ne $serverReceipt.verified_files) { throw 'Verified file count mismatch' }
$receipt = [ordered]@{
    status = 'VERIFIED'
    snapshot_path = $snapshotPath
    archive = ($archiveStem + '.tgz')
    archive_sha256 = $archiveDigest
    archive_bytes = (Get-Item -LiteralPath $archivePath).Length
    manifest_sha256 = $serverReceipt.manifest_sha256
    git_commit = $manifest.git_commit
    verified_files = $checked
    verified_bytes = $verifiedBytes
    verified_at = [System.DateTimeOffset]::Now.ToString('o')
}
$receipt | ConvertTo-Json | Set-Content -Encoding utf8 -LiteralPath (Join-Path $deliveryRoot ($archiveStem + '.local_verification.json'))
$receipt | ConvertTo-Json
