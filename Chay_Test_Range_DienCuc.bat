@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo Dang khoi dong Cong cu Do kiem Range RF 433MHz, Mac Ao & Thao Dien Cuc...
python "%~dp0tools\range_leadoff_test.py" %*
pause
