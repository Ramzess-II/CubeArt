@echo off
rem Build cubesim.exe from firmware sources (needs Visual Studio C++)
setlocal
set VC=C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat

call "%VC%" >nul
cd /d %~dp0
set M=..\..\main
cl /nologo /O2 /EHsc /std:c++17 /utf-8 /D_USE_MATH_DEFINES /I stubs /I %M% cubesim.cpp %M%\leds.cpp %M%\geometry.cpp %M%\effects.cpp %M%\mode_gravity.cpp %M%\mode_classic.cpp %M%\mode_toys.cpp %M%\mode_snake.cpp /Fe:cubesim.exe /Fo:obj\ || exit /b 1
