@echo off
cd /d "%~dp0"
if exist "%LOCALAPPDATA%\Programs\Python\Python312\python.exe" (
    "%LOCALAPPDATA%\Programs\Python\Python312\python.exe" tools\stm32_lora_logger_ui.py
) else (
    py -3 tools\stm32_lora_logger_ui.py
)
if errorlevel 1 pause
