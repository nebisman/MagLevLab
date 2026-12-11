# Compila y sube el sketch adelanto_control_maglev a una Waveshare ESP32-S3-Zero usando arduino-cli (Windows).
# Si falta arduino-cli, el core esp32 o alguna libreria, los instala antes de compilar.
#
# Uso desde cmd o con doble clic (el .bat llama a este script sin pedir permisos de ejecucion):
#   compile_upload_lev.bat           detecta el puerto automaticamente
#   compile_upload_lev.bat COM3      usa el puerto indicado
#   compile_upload_lev.bat -c        solo compila, no sube
#   compile_upload_lev.bat -i        solo instala arduino-cli, el core y las librerias
# Desde PowerShell:
#   powershell -ExecutionPolicy Bypass -File .\compile_upload_lev.ps1 [COM3 | -c | -i | -h]
#
# Variables de entorno opcionales (en cmd: set FQBN=...; en PowerShell: $env:FQBN = '...'):
#   FQBN          placa y opciones (por defecto esp32:esp32:waveshare_esp32_s3_zero, que envia Serial
#                 por el USB nativo; para una ESP32-S3 con conversor USB-serie como CH340 o CP2102
#                 use FQBN=esp32:esp32:esp32s3)
#   CORE_VERSION  version del core esp32 a instalar (por defecto 3.3.7, probada con este sketch)
#   BINDIR        donde instalar arduino-cli (por defecto %LOCALAPPDATA%\Programs\arduino-cli)

$ErrorActionPreference = 'Stop'

$SketchDir   = $PSScriptRoot
$Fqbn        = if ($env:FQBN) { $env:FQBN } else { 'esp32:esp32:waveshare_esp32_s3_zero' }
$Core        = 'esp32:esp32'
$CoreVersion = if ($env:CORE_VERSION) { $env:CORE_VERSION } else { '3.3.7' }
$BinDir      = if ($env:BINDIR) { $env:BINDIR } elseif ($env:LOCALAPPDATA) { Join-Path $env:LOCALAPPDATA 'Programs\arduino-cli' } else { Join-Path $HOME '.local/bin' }
$SoloCompilar = $false
$SoloInstalar = $false
$Puerto = ''

# URL del gestor de placas de Espressif; arduino-cli la lee de esta variable sin tocar su archivo de configuracion
$env:ARDUINO_BOARD_MANAGER_ADDITIONAL_URLS = 'https://espressif.github.io/arduino-esp32/package_esp32_index.json'

# librerias que usa adelanto_control_maglev.ino; por ahora ninguna porque el sensor y el actuador son
# funciones dummy. Agregar aqui las del sensor y el actuador reales, p. ej. 'Nombre@version'
$Librerias = @(
)

function Fallar([string]$Mensaje) {
    Write-Host "Error: $Mensaje" -ForegroundColor Red
    exit 1
}

function Mostrar-Ayuda {
    # imprime el comentario del comienzo de este archivo
    foreach ($linea in (Get-Content -LiteralPath $PSCommandPath)) {
        if ($linea -notmatch '^#') { break }
        Write-Host ($linea -replace '^# ?', '')
    }
}

foreach ($arg in $args) {
    if     ($arg -in '-c', '--compilar') { $SoloCompilar = $true }
    elseif ($arg -in '-i', '--instalar') { $SoloInstalar = $true }
    elseif ($arg -in '-h', '--help', '/?') { Mostrar-Ayuda; exit 0 }
    elseif ($arg -like '-*') { Fallar "opcion desconocida: $arg (use -h para ver la ayuda)" }
    else   { $Puerto = $arg }
}

function Instalar-ArduinoCli {
    # puede estar instalado pero fuera del PATH (por ejemplo si lo instalo una ejecucion anterior de este script)
    $env:PATH = $BinDir + [IO.Path]::PathSeparator + $env:PATH
    $cmd = Get-Command arduino-cli -CommandType Application -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($cmd) { return $cmd.Path }

    # Arduino IDE 2 trae su propio arduino-cli, que usa las mismas carpetas de cores y librerias
    $rutasIde = @()
    if ($env:LOCALAPPDATA) { $rutasIde += Join-Path $env:LOCALAPPDATA 'Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe' }
    if ($env:ProgramFiles) { $rutasIde += Join-Path $env:ProgramFiles 'Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe' }
    foreach ($ruta in $rutasIde) {
        if (Test-Path -LiteralPath $ruta) {
            Write-Host "==> Usando el arduino-cli de Arduino IDE: $ruta"
            return $ruta
        }
    }

    # version de 64 bits: en Windows ARM64 corre emulada, y las herramientas del core esp32 son de x64
    $url = 'https://downloads.arduino.cc/arduino-cli/arduino-cli_latest_Windows_64bit.zip'
    $zip = Join-Path ([IO.Path]::GetTempPath()) "arduino-cli_$PID.zip"
    Write-Host "==> Instalando arduino-cli en $BinDir"
    try {
        # PowerShell 5.1 no siempre activa TLS 1.2, que exige el servidor de descargas
        [Net.ServicePointManager]::SecurityProtocol = [Net.ServicePointManager]::SecurityProtocol -bor [Net.SecurityProtocolType]::Tls12
        # la barra de progreso hace muy lenta la descarga en PowerShell 5.1
        $ProgressPreference = 'SilentlyContinue'
        New-Item -ItemType Directory -Force -Path $BinDir | Out-Null
        Invoke-WebRequest -Uri $url -OutFile $zip -UseBasicParsing
        Expand-Archive -LiteralPath $zip -DestinationPath $BinDir -Force
    } catch {
        Fallar "no se pudo descargar o descomprimir arduino-cli: $($_.Exception.Message)"
    } finally {
        Remove-Item -LiteralPath $zip -Force -ErrorAction SilentlyContinue
    }

    $exe = Join-Path $BinDir 'arduino-cli.exe'
    if (-not (Test-Path -LiteralPath $exe)) { Fallar "no se pudo instalar arduino-cli" }
    Write-Host "    Agregue $BinDir a la variable Path del usuario para usar arduino-cli fuera de este script"
    return $exe
}

function Instalar-Core {
    $plataformas = @(& $Cli core list)
    if ($LASTEXITCODE -ne 0) { Fallar "arduino-cli core list fallo" }
    if ($plataformas -match ('^' + [regex]::Escape($Core) + '\s')) { return }

    Write-Host "==> Instalando el core $Core@$CoreVersion (descarga grande, puede tardar varios minutos)"
    & $Cli core update-index
    if ($LASTEXITCODE -ne 0) { Fallar "no se pudo actualizar el indice de placas" }
    & $Cli core install "$Core@$CoreVersion"
    if ($LASTEXITCODE -ne 0) { Fallar "no se pudo instalar el core $Core@$CoreVersion" }
}

function Instalar-Librerias {
    if ($Librerias.Count -eq 0) { return }
    $instaladas = @(& $Cli lib list)
    if ($LASTEXITCODE -ne 0) { Fallar "arduino-cli lib list fallo" }
    $faltantes = @()
    foreach ($lib in $Librerias) {
        # se compara solo el nombre, sin la version
        $nombre = ($lib -split '@')[0]
        if (-not ($instaladas -match ('^' + [regex]::Escape($nombre) + '\s'))) { $faltantes += $lib }
    }
    if ($faltantes.Count -eq 0) { return }

    Write-Host "==> Instalando librerias: $($faltantes -join ', ')"
    & $Cli lib update-index
    if ($LASTEXITCODE -ne 0) { Fallar "no se pudo actualizar el indice de librerias" }
    & $Cli lib install $faltantes
    if ($LASTEXITCODE -ne 0) { Fallar "no se pudieron instalar las librerias" }
}

function Buscar-Puerto {
    $json = (& $Cli board list --format json) -join "`n"
    if ($LASTEXITCODE -ne 0 -or -not $json) { return '' }
    $datos = $json | ConvertFrom-Json
    # arduino-cli 1.x entrega {"detected_ports": [...]}; las versiones 0.x, la lista sola
    $detectados = if ($datos.PSObject.Properties['detected_ports']) { $datos.detected_ports } else { $datos }
    $serie = @($detectados | Where-Object { $_.port -and $_.port.protocol -eq 'serial' })
    # preferimos un dispositivo de Espressif (VID 0x303A); si no hay, el primer puerto serie
    $elegido = $serie | Where-Object { $_.port.properties.vid -eq '0x303A' } | Select-Object -First 1
    if (-not $elegido) { $elegido = $serie | Select-Object -First 1 }
    if ($elegido) { return $elegido.port.address }
    return ''
}

$Cli = Instalar-ArduinoCli
Instalar-Core
Instalar-Librerias

if ($SoloInstalar) {
    Write-Host "==> Entorno listo"
    exit 0
}

Write-Host "==> Compilando $SketchDir ($Fqbn)"
& $Cli compile --fqbn $Fqbn $SketchDir
if ($LASTEXITCODE -ne 0) { Fallar "la compilacion fallo" }

if ($SoloCompilar) {
    exit 0
}

if (-not $Puerto) {
    $Puerto = Buscar-Puerto
    if (-not $Puerto) {
        Fallar ("no se encontro ninguna placa conectada. Indique el puerto: compile_upload_lev.bat COM3`n" +
                "       Si la placa no aparece en el Administrador de dispositivos como puerto COM, instale el driver " +
                "del conversor USB-serie (CH340: CH341SER de WCH; CP2102: Silicon Labs).")
    }
}

Write-Host "==> Subiendo a $Puerto"
& $Cli upload --fqbn $Fqbn -p $Puerto $SketchDir
if ($LASTEXITCODE -ne 0) {
    # la ESP32-S3-Zero usa el USB nativo; si el programa en la placa lo bloquea hay que entrar a modo descarga a mano
    Fallar ("al subir. Cierre cualquier otro programa que tenga abierto $Puerto (p. ej. el monitor serie de Arduino IDE).`n" +
            "       Si sigue fallando, mantenga presionado BOOT, presione y suelte RESET (EN), suelte BOOT y vuelva a intentarlo.")
}
Write-Host "==> Listo"
# los mensajes de arranque salen antes de que se abra el monitor; con un conversor USB-serie (CH340,
# CP2102) los primeros caracteres pueden verse como basura: son restos recibidos a la velocidad de
# carga (921600 baud) mientras la placa arrancaba
Write-Host "==> Monitor serie a 115200 baud (Ctrl+C para salir). Presione RESET (EN) para ver los mensajes de arranque."
& $Cli monitor -p $Puerto -c baudrate=115200
exit $LASTEXITCODE
