@echo off
chcp 65001 >nul
cd /d %~dp0

echo [1/2] 编译...
"D:\clion\CLion 2026.2.1\bin\ninja\win\x64\ninja.exe" -C build\Debug
if errorlevel 1 goto fail

echo.
echo [2/2] 烧录...
"C:\Users\38423\Desktop\servo\tools\openocd\bin\openocd.exe" ^
  -s "C:\Users\38423\Desktop\servo\tools\openocd\openocd\scripts" ^
  -f interface\stlink.cfg -f target\stm32f1x.cfg ^
  -c "program build/Debug/new_error.elf verify reset exit"
if errorlevel 1 goto fail

echo.
echo ===== 烧录成功 =====
pause
exit /b 0

:fail
echo.
echo ===== 失败，看上面的报错 =====
pause
exit /b 1
