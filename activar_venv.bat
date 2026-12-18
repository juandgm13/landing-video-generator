@echo off
setlocal EnableExtensions
cd /d "%~dp0"

REM Carpeta donde se copia el Python embebido (portable) y config del venv
set "EMBED_DIR=%~dp0python-embebido"
set "VENV_CFG=%~dp0.venv\pyvenv.cfg"

REM Si no existe la carpeta venv, crear el entorno virtual
if not exist .venv (
    call :crear_venv
    if errorlevel 1 goto :error
)

REM Si el venv usa el Python embebido, apuntar pyvenv.cfg a la ruta actual
REM (permite mover/copiar la carpeta a otra ruta, unidad o equipo)
if exist "%EMBED_DIR%\python.exe" if exist "%VENV_CFG%" call :ajustar_pyvenv

REM Abrir PowerShell, permitir scripts en esta sesión y activar el venv
powershell -NoExit -Command "Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass; .\.venv\Scripts\Activate.ps1"
exit /b 0


:crear_venv
choice /C SN /M "Embeber el Python actual en esta carpeta para hacer el venv portable"
if errorlevel 2 goto :venv_sistema

REM base_prefix apunta a la instalación real aunque se lance desde otro venv
set "PY_BASE="
for /f "delims=" %%P in ('python -c "import sys;print(sys.base_prefix)" 2^>nul') do set "PY_BASE=%%P"
if not defined PY_BASE (
    echo ERROR: no se encontro 'python' en el PATH.
    exit /b 1
)

echo Copiando Python desde "%PY_BASE%" a "%EMBED_DIR%"...
REM Se excluyen los paquetes instalados globalmente y las caches
robocopy "%PY_BASE%" "%EMBED_DIR%" /E /XD "%PY_BASE%\Lib\site-packages" __pycache__ /NFL /NDL /NJH /NJS /NP
if errorlevel 8 (
    echo ERROR: fallo al copiar Python con robocopy.
    exit /b 1
)
if not exist "%EMBED_DIR%\Lib\site-packages" mkdir "%EMBED_DIR%\Lib\site-packages"

echo Creando entorno virtual con el Python embebido...
"%EMBED_DIR%\python.exe" -m venv .venv
exit /b %errorlevel%

:venv_sistema
echo Creando entorno virtual...
python -m venv .venv
exit /b %errorlevel%


:ajustar_pyvenv
REM Reescribe 'home' y 'executable' solo si ya apuntaban a python-embebido
powershell -NoProfile -ExecutionPolicy Bypass -Command ^
    "$f=$env:VENV_CFG; $e=$env:EMBED_DIR.Replace('$','$$');" ^
    "$l=[IO.File]::ReadAllLines($f) | ForEach-Object {" ^
    "  $_ -replace '^(home\s*=\s*).*python-embebido\s*$', ('${1}'+$e)" ^
    "     -replace '^(executable\s*=\s*).*python-embebido\\python\.exe\s*$', ('${1}'+$e+'\python.exe') };" ^
    "[IO.File]::WriteAllLines($f, [string[]]$l)"
exit /b 0


:error
echo No se pudo crear el entorno virtual.
pause
exit /b 1
