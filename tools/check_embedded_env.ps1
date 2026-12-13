# Read-only environment check for the STM32F103 VS Code workflow.
$commands = @(
    'code',
    'cmake',
    'ninja',
    'arm-none-eabi-gcc',
    'openocd'
)

foreach ($name in $commands) {
    $found = Get-Command $name -ErrorAction SilentlyContinue
    if ($null -eq $found) {
        Write-Output "MISSING  $name"
    } else {
        Write-Output "FOUND    $name -> $($found.Source)"
    }
}

Write-Output ''
Write-Output 'ST-Link is verified by the first successful flash/debug session in VS Code.'
