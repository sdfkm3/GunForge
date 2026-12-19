param(
    [string]$ProxyPrefix = $env:GUNFORGE_GITHUB_PROXY
)

$ErrorActionPreference = 'Stop'

$projectRoot = Resolve-Path (Join-Path $PSScriptRoot '..')
$dependencyRoot = Join-Path $projectRoot 'third_party'
$archiveRoot = Join-Path $dependencyRoot 'archives'

New-Item -ItemType Directory -Force -Path $archiveRoot | Out-Null

$dependencies = @(
    @{
        Name = 'raylib'
        Url = 'https://github.com/raysan5/raylib/archive/refs/heads/master.tar.gz'
        Marker = 'CMakeLists.txt'
    },
    @{
        Name = 'JoltPhysics'
        Url = 'https://github.com/jrouwe/JoltPhysics/archive/refs/heads/master.tar.gz'
        Marker = 'CMakeLists.txt'
    },
    @{
        Name = 'imgui'
        Url = 'https://github.com/ocornut/imgui/archive/refs/heads/docking.tar.gz'
        Marker = 'imgui.h'
    },
    @{
        Name = 'rlimgui'
        Url = 'https://github.com/raylib-extras/rlImGui/archive/refs/heads/master.tar.gz'
        Marker = 'rlImGui.cpp'
    }
)

foreach ($dependency in $dependencies)
{
    $name = $dependency.Name
    $target = Join-Path $dependencyRoot $name
    $marker = Join-Path $target $dependency.Marker
    $archive = Join-Path $archiveRoot "$name.tar.gz"

    if (Test-Path $marker)
    {
        Write-Host "[SKIP] $name already exists."
        continue
    }

    $url = $dependency.Url
    if (-not [string]::IsNullOrWhiteSpace($ProxyPrefix))
    {
        $url = $ProxyPrefix.TrimEnd('/') + '/' + $url
    }

    Write-Host "[DOWNLOAD] $name"
    Write-Host "           $url"

    if (-not (Test-Path $archive))
    {
        & curl.exe -L --fail --retry 5 --retry-delay 3 -C - -o $archive $url
        if ($LASTEXITCODE -ne 0)
        {
            throw "Failed to download $name. You can rerun this script to resume."
        }
    }

    # Use Windows tar explicitly. Git Bash tar can misinterpret a Windows path
    # such as D:\... as a remote host name.
    $systemTar = Join-Path $env:SystemRoot 'System32\tar.exe'
    if (-not (Test-Path $systemTar))
    {
        throw "Windows tar was not found: $systemTar"
    }

    & $systemTar -tzf $archive | Out-Null
    if ($LASTEXITCODE -ne 0)
    {
        Remove-Item -Force $archive -ErrorAction SilentlyContinue
        throw "Downloaded archive is incomplete: $name. Rerun this script to download it again."
    }

    $extractRoot = Join-Path $dependencyRoot "_extract_$name"
    Remove-Item -Recurse -Force $extractRoot -ErrorAction SilentlyContinue
    New-Item -ItemType Directory -Force -Path $extractRoot | Out-Null

    & $systemTar -xzf $archive -C $extractRoot
    if ($LASTEXITCODE -ne 0)
    {
        throw "Failed to extract $archive"
    }

    $extractedRoot = Get-ChildItem -Path $extractRoot -Directory | Select-Object -First 1
    if ($null -eq $extractedRoot)
    {
        throw "Archive did not contain a source directory: $archive"
    }

    Remove-Item -Recurse -Force $target -ErrorAction SilentlyContinue
    Move-Item -Path $extractedRoot.FullName -Destination $target
    Remove-Item -Recurse -Force $extractRoot -ErrorAction SilentlyContinue
    Remove-Item -Force $archive -ErrorAction SilentlyContinue

    Write-Host "[DONE] $name"
}

Write-Host ''
Write-Host 'All dependencies are ready.'
Write-Host 'You can now configure and build the project.'
