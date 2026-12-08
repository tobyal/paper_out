$ErrorActionPreference = 'Stop'
# Native Windows tar -t emits locale-dependent names; Python reads UTF-8 headers.
& python (Join-Path $PSScriptRoot 'verify_v5_delivery.py')
if ($LASTEXITCODE -ne 0) { throw 'V5 private delivery verification failed; preserve partial output for inspection' }
