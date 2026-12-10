#!/bin/sh
# Assumption: hello-world-server is already running

set -x

./hello-world-client 9995 30 30 1
./hello-world-client 9995 30 10 1

./hello-world-client2 9995 30 30 1
./hello-world-client2 9995 30 10 1

./hello-world-coroutine-client2 9995 30 30 1
./hello-world-coroutine-client2 9995 30 10 1
