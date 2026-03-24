@echo off
chcp 65001 >nul
echo ==========================================
echo   CloudCompare 林业点云处理工具
echo   黄青青教授 - 北京林业大学
echo ==========================================
echo.

set "LAS_FILE=C:\Users\cjy\Documents\WeChat Files\huangqqchenjy\FileStorage\File\2023-09\DJI_202309021106_026_Zenmuse-L1-mission.las"
set "CC_PATH=C:\Program Files\CloudCompare\CloudCompare.exe"

if not exist "%CC_PATH%" (
    echo 错误: 找不到 CloudCompare
    echo 请确认已安装 CloudCompare
    pause
    exit /b 1
)

echo 正在启动 CloudCompare...
echo 文件: %LAS_FILE%
echo.

REM 启动 CloudCompare 并打开 LAS 文件
REM -O: 打开文件
REM -NO_TIMESTAMP: 不显示时间戳
REM -C_EXPORT_FMT LAS: 默认导出格式

"%CC_PATH%" -O "%LAS_FILE%" -NO_TIMESTAMP

echo.
echo CloudCompare 已启动
pause
