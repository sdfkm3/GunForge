$ErrorActionPreference = 'SilentlyContinue'

$projectRoot = Resolve-Path (Join-Path $PSScriptRoot '..')
$dependencyRoot = Join-Path $projectRoot 'third_party'
$archiveRoot = Join-Path $dependencyRoot 'archives'

$dependencies = @(
    @{ Name = 'raylib'; Marker = 'CMakeLists.txt' },
    @{ Name = 'JoltPhysics'; Marker = 'CMakeLists.txt' },
    @{ Name = 'imgui'; Marker = 'imgui.h' },
    @{ Name = 'rlimgui'; Marker = 'rlImGui.cpp' }
)

Write-Host 'Watching dependency download progress. Press Ctrl+C to stop.'
Write-Host ''

while ($true)
{
    Clear-Host
    Write-Host "GunForge dependency monitor"
    Write-Host (Get-Date -Format 'yyyy-MM-dd HH:mm:ss')
    Write-Host ''

    Write-Host 'Downloads:'
    $archives = Get-ChildItem -Path $archiveRoot -Filter '*.tar.gz' |
        Sort-Object LastWriteTime -Descending

    if ($null -eq $archives)
    {
        Write-Host '  No active archive file.'
    }
    else
    {
        foreach ($archive in $archives)
        {
            $sizeMb = $archive.Length / 1MB
            Write-Host ('  {0}: {1:N2} MB' -f $archive.Name, $sizeMb)
        }
    }

    Write-Host ''
    Write-Host 'Prepared dependencies:'

    foreach ($dependency in $dependencies)
    {
        $marker = Join-Path (Join-Path $dependencyRoot $dependency.Name) $dependency.Marker
        if (Test-Path $marker)
        {
            Write-Host ('  [DONE] {0}' -f $dependency.Name)
        }
        else
        {
            Write-Host ('  [....] {0}' -f $dependency.Name)
        }
    }

    Write-Host ''
    Write-Host 'Press Ctrl+C to close this monitor.'

    Start-Sleep -Seconds 2
}
