# scripts/package_release.ps1 — 打发布用的源码包：astra-ksp-<版本>-win64.zip 与对应 .sha256
#
# 用途：一条命令从工作区生成待上传 Releases 的两个文件，替代手工压缩。
#
# 口径：
#   - 包根目录固定 astra-ksp-<版本>，版本取自 pyproject.toml 的 `version = "x.y.z"`
#   - 这是**源码包**：install.ps1 要现场用本机 csc.exe 编译 csharp/，ASTRA 运行时按相对路径读
#     knowledge/，所以 src/、csharp/、knowledge/、install.ps1 缺一不可
#   - 不打进包：宣发素材（docs/media 约 1.8 MB、scripts/showcase 约 160 KB）、历史档案
#     （docs/history 约 128 KB）、运行时状态（missions/、.cache/、*.log）、虚拟环境与工具缓存。
#     这些都是仓库里该有的东西，只是与「装起来用起来」无关
#   - 测试与 fixtures 保留：包内 `python -m pytest` 是安装后最快的自检手段
#   - .sha256 与 Releases 上的历史格式一致：64 位小写十六进制 + CRLF（66 字节）
#
# 用法：
#   pwsh -NoProfile -File scripts/package_release.ps1
#   pwsh -NoProfile -File scripts/package_release.ps1 -OutDir D:\tmp
#   pwsh -NoProfile -File scripts/package_release.ps1 -IncludeMedia      # 连 docs/media 一起打
param(
    [string]$OutDir = '',
    [switch]$IncludeMedia
)
$ErrorActionPreference = 'Stop'

$repo = Split-Path -Parent $PSScriptRoot
$pyproject = Join-Path $repo 'pyproject.toml'
$versionLine = Select-String -Path $pyproject -Pattern '^\s*version\s*=\s*"([^"]+)"' | Select-Object -First 1
if (-not $versionLine) { throw "cannot read the version from $pyproject" }
$version = $versionLine.Matches[0].Groups[1].Value
$rootName = "astra-ksp-$version"
if (-not $OutDir) { $OutDir = Join-Path $repo 'dist' }
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null

# 逐条列进包里 — 白名单，新增顶层目录时忘了加会在这里露出来
$includeFiles = @(
    'install.ps1', 'pyproject.toml', 'README.md', 'README.en.md', 'CHANGELOG.md',
    'LICENSE', 'AGENTS.md', '.mcp.json', '.gitignore'
)
$includeDirs = @('src', 'csharp', 'knowledge', 'docs', 'scripts', 'tests')

# 目录内的排除前缀（相对仓库根，正斜杠）。宣发与历史档案是这套排除表的主要理由
$excludeDirs = @(
    'docs/history',        # 128 KB 的重写说明，只对维护者有意义
    'docs/media',          # 1.8 MB 图片，README 走绝对 URL 引用
    'docs/video',          # 上传笔记
    'scripts/showcase',    # 宣发视频/美术生成脚本
    '.venv', '.cache', '.pytest_cache', '.ruff_cache', 'dist', 'build',
    'missions', 'recordings', '.scratch',
    '__pycache__', 'csharp/build', 'csharp/KspAutomationBridge/bin', 'csharp/KspAutomationBridge/obj'
)
if ($IncludeMedia) { $excludeDirs = $excludeDirs | Where-Object { $_ -ne 'docs/media' } }

$staging = Join-Path ([System.IO.Path]::GetTempPath()) ("astra-pkg-" + [guid]::NewGuid().ToString('N'))
$stageRoot = Join-Path $staging $rootName
New-Item -ItemType Directory -Force -Path $stageRoot | Out-Null

function Test-Excluded([string]$rel) {
    $rel = $rel.Replace('\', '/')
    if ([System.IO.Path]::GetFileName($rel) -match '\.(log|pyc|pyo)$') { return $true }
    # 构建元数据（pip install -e 会重新生成），不该进包
    if ($rel -match '(^|/)[^/]+\.egg-info(/|$)') { return $true }
    foreach ($ex in $excludeDirs) {
        if ($rel -eq $ex -or $rel.StartsWith("$ex/")) { return $true }
    }
    return $false
}

$copied = 0
try {
    foreach ($f in $includeFiles) {
        $src = Join-Path $repo $f
        if (-not (Test-Path $src)) { throw "missing include: $f" }
        Copy-Item $src (Join-Path $stageRoot $f) -Force
        $copied++
    }
    foreach ($d in $includeDirs) {
        $top = Join-Path $repo $d
        if (-not (Test-Path $top)) { throw "missing include dir: $d" }
        Get-ChildItem $top -Recurse -File -Force | ForEach-Object {
            $rel = [System.IO.Path]::GetRelativePath($repo, $_.FullName)
            if (Test-Excluded $rel) { return }
            $dest = Join-Path $stageRoot $rel
            New-Item -ItemType Directory -Force -Path (Split-Path -Parent $dest) | Out-Null
            Copy-Item $_.FullName $dest -Force
            $copied++
        }
    }

    $zip = Join-Path $OutDir "$rootName-win64.zip"
    if (Test-Path $zip) { Remove-Item $zip -Force }
    Compress-Archive -Path (Join-Path $staging $rootName) -DestinationPath $zip -CompressionLevel Optimal

    $hash = (Get-FileHash $zip -Algorithm SHA256).Hash.ToLowerInvariant()
    $shaFile = "$zip.sha256"
    [System.IO.File]::WriteAllText($shaFile, "$hash`r`n", [System.Text.Encoding]::ASCII)

    $raw = (Get-ChildItem $stageRoot -Recurse -File | Measure-Object -Property Length -Sum).Sum
    $zipSize = (Get-Item $zip).Length
    Write-Host ''
    Write-Host ("package : {0}" -f $zip)
    Write-Host ("sha256  : {0}" -f $shaFile)
    Write-Host ("files   : {0}" -f $copied)
    Write-Host ("raw     : {0:N2} MB -> zip {1:N2} MB" -f ($raw / 1MB), ($zipSize / 1MB))
    Write-Host ("version : {0}" -f $version)
    Write-Host ''
    Write-Host 'top-level sizes inside the package:'
    Get-ChildItem $stageRoot -Force | Sort-Object { -($(if ($_.PSIsContainer) { (Get-ChildItem $_.FullName -Recurse -File | Measure-Object Length -Sum).Sum } else { $_.Length })) } |
        ForEach-Object {
            $size = if ($_.PSIsContainer) { (Get-ChildItem $_.FullName -Recurse -File | Measure-Object Length -Sum).Sum } else { $_.Length }
            Write-Host ("  {0,9:N1} KB  {1}" -f ($size / 1KB), $_.Name)
        }
    Write-Host ''
    Write-Host 'what the zip left out (repo still keeps all of it):'
    foreach ($ex in ($excludeDirs | Where-Object { $_ -notmatch '^(build|dist)$' })) {
        Write-Host ("  - {0}" -f $ex)
    }
} finally {
    Remove-Item $staging -Recurse -Force -ErrorAction SilentlyContinue
}
