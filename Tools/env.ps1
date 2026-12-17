$root = Split-Path -Parent $PSScriptRoot
Set-Location -LiteralPath $root
$env:TMP = Join-Path $root '.cache\tmp'
$env:TEMP = $env:TMP
$env:TMPDIR = $env:TMP
New-Item -ItemType Directory -Force -Path $env:TMP | Out-Null
$env:PLATFORMIO_CORE_DIR = Join-Path $root '.cache\pio'
$env:PLATFORMIO_SETTING_ENABLE_TELEMETRY = 'no'
$env:PIP_CACHE_DIR = Join-Path $root '.cache\pip'
$env:PYTHONUTF8 = '1'
$env:PYTEST_ADDOPTS = '-o cache_dir=.cache/pytest'
$env:ZIG_LOCAL_CACHE_DIR = Join-Path $root '.cache\zig'
$env:ZIG_GLOBAL_CACHE_DIR = Join-Path $root '.cache\zig-global'
$env:Path = "$root\.venv\Scripts;$env:Path"
