@echo off
chcp 65001 >nul
title AGV - HOME - LAY PALLET - TRA PALLET
cd /d "%~dp0"

echo ============================================================================
echo    Xe di den HOME. Khi xe dung tai HOME, nhap RUN roi nhan Enter.
echo ============================================================================
echo.

if exist "C:\Users\cheesecong\AppData\Local\Programs\Python\Python310\python.exe" (
    "C:\Users\cheesecong\AppData\Local\Programs\Python\Python310\python.exe" "%~dp0main_AGV.py" %*
) else (
    python "%~dp0main_AGV.py" %*
)

echo.
echo ============================================================================
echo    Da ket thuc phien chay AGV. Nhan phim bat ky de dong cua so...
echo ============================================================================
pause >nul
