@echo off
chcp 65001 >nul
echo ==========================================
echo   查看地面分割结果
echo   ForestQSM Pro - 黄青青教授
echo ==========================================
echo.

set "GROUND=C:\Users\cjy\.openclaw\workspace\projects\forest-qsm-pro\data\segmented\ground_points.xyz"
set "VEG=C:\Users\cjy\.openclaw\workspace\projects\forest-qsm-pro\data\segmented\vegetation_points.xyz"
set "CC_PATH=C:\Program Files\CloudCompare\CloudCompare.exe"

if not exist "%CC_PATH%" (
    echo 错误: 找不到 CloudCompare
    pause
    exit /b 1
)

echo 正在加载分割结果...
echo 地面点: %GROUND%
echo 植被点: %VEG%
echo.

REM 同时打开地面点和植被点
"%CC_PATH%" -O "%GROUND%" -O "%VEG%" -NO_TIMESTAMP

echo.
echo CloudCompare 已启动
echo.
echo 查看建议:
echo   1. 选中 ground_points - 设置为灰色或棕色
echo   2. 选中 vegetation_points - 设置为绿色
echo   3. 对比查看分割效果
echo.
pause
