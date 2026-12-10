@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo Установка из локальной папки wheels (если она подготовлена)...
if not exist wheels\*.whl (
  echo Не найдены wheel-файлы в папке wheels.
  echo Подготовьте wheels на компьютере с интернетом или используйте онлайн-установку.
  pause
  exit /b 1
)
py -3.11 -m pip install --no-index --find-links=wheels -r requirements.txt
if errorlevel 1 echo Ошибка установки зависимостей.
pause
