@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo ============================================================
echo   多模态仿生指尖实验台 (Tactile-ProjA-01) 本地 Web 控制台
echo   启动后请浏览器访问: http://127.0.0.1:8796/
echo ============================================================
if exist "%USERPROFILE%\.platformio\penv\Scripts\python.exe" (
    "%USERPROFILE%\.platformio\penv\Scripts\python.exe" tactile_panel.py
) else (
    python tactile_panel.py
)
pause
