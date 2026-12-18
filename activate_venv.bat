@echo off
setlocal EnableExtensions
cd /d "%~dp0"

REM Folder holding the embedded (portable) Python, and the venv config file
set "EMBED_DIR=%~dp0python-embedded"
set "VENV_CFG=%~dp0.venv\pyvenv.cfg"

REM If the venv folder does not exist, create the virtual environment
if not exist .venv (
    call :create_venv
    if errorlevel 1 goto :error
)

REM If the venv uses the embedded Python, point pyvenv.cfg to the current path
REM (lets the folder be moved/copied to another path, drive or machine)
if exist "%EMBED_DIR%\python.exe" if exist "%VENV_CFG%" call :fix_pyvenv

REM Open PowerShell, allow scripts for this session and activate the venv
powershell -NoExit -Command "Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass; .\.venv\Scripts\Activate.ps1"
exit /b 0


:create_venv
choice /C YN /M "Embed the current Python in this folder to make the venv portable"
if errorlevel 2 goto :system_venv

REM base_prefix points to the real installation even when run from another venv
set "PY_BASE="
for /f "delims=" %%P in ('python -c "import sys;print(sys.base_prefix)" 2^>nul') do set "PY_BASE=%%P"
if not defined PY_BASE (
    echo ERROR: 'python' was not found in PATH.
    exit /b 1
)

echo Copying Python from "%PY_BASE%" to "%EMBED_DIR%"...
REM Globally installed packages and caches are excluded
robocopy "%PY_BASE%" "%EMBED_DIR%" /E /XD "%PY_BASE%\Lib\site-packages" __pycache__ /NFL /NDL /NJH /NJS /NP
if errorlevel 8 (
    echo ERROR: robocopy failed to copy Python.
    exit /b 1
)
if not exist "%EMBED_DIR%\Lib\site-packages" mkdir "%EMBED_DIR%\Lib\site-packages"

echo Creating virtual environment with the embedded Python...
"%EMBED_DIR%\python.exe" -m venv .venv
exit /b %errorlevel%

:system_venv
echo Creating virtual environment...
python -m venv .venv
exit /b %errorlevel%


:fix_pyvenv
REM Rewrite 'home' and 'executable' only if they already pointed to python-embedded
powershell -NoProfile -ExecutionPolicy Bypass -Command ^
    "$f=$env:VENV_CFG; $e=$env:EMBED_DIR.Replace('$','$$');" ^
    "$l=[IO.File]::ReadAllLines($f) | ForEach-Object {" ^
    "  $_ -replace '^(home\s*=\s*).*python-embedded\s*$', ('${1}'+$e)" ^
    "     -replace '^(executable\s*=\s*).*python-embedded\\python\.exe\s*$', ('${1}'+$e+'\python.exe') };" ^
    "[IO.File]::WriteAllLines($f, [string[]]$l)"
exit /b 0


:error
echo Could not create the virtual environment.
pause
exit /b 1
