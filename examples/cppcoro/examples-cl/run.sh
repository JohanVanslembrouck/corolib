#!/bin/bash

set -x 

# Eager start tasks
# -----------------

./cle-cd_server2_client2
sleep 1

./cle-cd_server2 &> cle-cd_server2.txt &
sleep 1
./cle-cd_client2
sleep 1
cat cle-cd_server2.txt
sleep 1

./cle-echo_server2_client2
sleep 1

./cle-echo_server2 &> cle-echo_server2.txt &
sleep 1
./cle-echo_client2
sleep 1
cat cle-echo_server2.txt
sleep 1

./cle-multiple_echo_server2_client2
sleep 1

./cle-multiple_echo_server2 &> cle-multiple_echo_server2.txt &
sleep 1
./cle-multiple_echo_client2
sleep 1
cat cle-multiple_echo_server2.txt
sleep 1

./cle-udp_server2_client2
sleep 1

./cle-udp_server2 &> cle-udp_server2.txt &
sleep 1
./cle-udp_client2
sleep 1
cat cle-udp_server2.txt
sleep 1

./cle-file_write_read2

# Lazy start tasks
# ----------------

./cll-cd_server2_client2
sleep 1

./cll-cd_server2 &> cll-cd_server2.txt &
sleep 1
./cll-cd_client2
sleep 1
cat cll-cd_server2.txt
sleep 1

./cll-echo_server2_client2
sleep 1

./cll-echo_server2 &> cll-echo_server2.txt &
sleep 1
./cll-echo_client2
sleep 1
cat cll-echo_server2.txt
sleep 1

./cll-multiple_echo_server2_client2
sleep 1

./cll-multiple_echo_server2 &> cll-multiple_echo_server2.txt &
sleep 1
./cll-multiple_echo_client2
sleep 1
cat cll-multiple_echo_server2.txt
sleep 1

./cll-udp_server2_client2
sleep 1

./cll-udp_server2 &> cll-udp_server2.txt &
sleep 1
./cll-udp_client2
sleep 1
cat cll-udp_server2.txt
sleep 1

./cll-file_write_read2
