param(
    [Parameter(Mandatory = $true)]
    [string]$Elf
)

$cli = 'C:\Users\zyr20\AppData\Local\stm32cube\bundles\programmer\2.24.0+st.1\bin\STM32_Programmer_CLI.exe'
$tmp = Join-Path $env:TEMP 'fw.elf'

Copy-Item $Elf $tmp -Force

if (-not (Test-Path $cli)) {
    Write-Host "Programmer CLI not found: $cli"
    exit 1
}

& $cli '-c' 'port=SWD' 'mode=UR' '-w' $tmp '-v' '-rst'
