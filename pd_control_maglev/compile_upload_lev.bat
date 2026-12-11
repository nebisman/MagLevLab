@echo off
rem Compila y sube el sketch de esta carpeta a una ESP32-S3; instala arduino-cli, el core esp32 y las
rem librerias si faltan. Todo el trabajo lo hace compile_upload_lev.ps1 (ver alli las opciones).
rem Uso: compile_upload_lev.bat [COM3 | -c | -i | -h]
setlocal
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0compile_upload_lev.ps1" %*
set ERR=%ERRORLEVEL%
rem con doble clic la ventana se cierra al terminar: ante un error se pausa para poder leerlo
if not "%ERR%"=="0" pause
exit /b %ERR%
