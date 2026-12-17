REM Eager start tasks
REM -----------------

cle-cd_server2_client2.exe
timeout /t 1 /nobreak >nul

START /B cle-cd_server2.exe > cle-cd_server2.txt 2>&1
timeout /t 1 /nobreak >nul
cle-cd_client2.exe
timeout /t 1 /nobreak >nul
type cle-cd_server2.txt
timeout /t 1 /nobreak >nul

cle-echo_server2_client2.exe
timeout /t 1 /nobreak >nul

START /B cle-echo_server2.exe > cle-echo_server2.txt 2>&1
timeout /t 1 /nobreak >nul
cle-echo_client2.exe
timeout /t 1 /nobreak >nul
type cle-echo_server2.txt
timeout /t 1 /nobreak >nul

cle-multiple_echo_server2_client2.exe
timeout /t 1 /nobreak >nul

START /B cle-multiple_echo_server2.exe > cle-multiple_echo_server2.txt 2>&1
timeout /t 1 /nobreak >nul
cle-multiple_echo_client2.exe
timeout /t 1 /nobreak >nul
type cle-multiple_echo_server2.txt
timeout /t 1 /nobreak >nul

cle-udp_server2_client2.exe
timeout /t 1 /nobreak >nul

START /B cle-udp_server2.exe > cle-udp_server2.txt 2>&1
timeout /t 1 /nobreak >nul
cle-udp_client2.exe
timeout /t 1 /nobreak >nul
type cle-udp_server2.txt
timeout /t 1 /nobreak >nul

cle-file_write_read2.exe

REM Lazy start tasks
REM ----------------

cll-cd_server2_client2.exe
timeout /t 1 /nobreak >nul

START /B cll-cd_server2.exe > cll-cd_server2.txt 2>&1
timeout /t 1 /nobreak >nul
cll-cd_client2.exe
timeout /t 1 /nobreak >nul
type cll-cd_server2.txt
timeout /t 1 /nobreak >nul

cll-echo_server2_client2.exe
timeout /t 1 /nobreak >nul

START /B cll-echo_server2.exe > cll-echo_server2.txt 2>&1
timeout /t 1 /nobreak >nul
cll-echo_client2.exe
timeout /t 1 /nobreak >nul
type cll-echo_server2.txt
timeout /t 1 /nobreak >nul

cll-multiple_echo_server2_client2.exe
timeout /t 1 /nobreak >nul

START /B cll-multiple_echo_server2.exe > cll-multiple_echo_server2.txt 2>&1
timeout /t 1 /nobreak >nul
cll-multiple_echo_client2.exe
timeout /t 1 /nobreak >nul
type cll-multiple_echo_server2.txt
timeout /t 1 /nobreak >nul

cll-udp_server2_client2.exe
timeout /t 1 /nobreak >nul

START /B cll-udp_server2.exe > cll-udp_server2.txt 2>&1
timeout /t 1 /nobreak >nul
cll-udp_client2.exe
timeout /t 1 /nobreak >nul
type cll-udp_server2.txt
timeout /t 1 /nobreak >nul

cll-file_write_read2.exe
