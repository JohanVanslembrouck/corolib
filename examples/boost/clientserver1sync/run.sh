#!/bin/sh
# Assumption: ../clientserver1/cs1-server (or ../clientserver1/cs1l-server) 
# and ../clientserver1/cs1-clientserver (or ../clientserver1/cs1l-clientserver) are already running

set -x

./cs1s-client0
./cs1s-client1
./cs1s-client3WA
