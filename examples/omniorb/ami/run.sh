#!/bin/sh
# Assumption: ../event/eg2_impl2 is already running

set -x

./echo_callback
./echo_callback2
./echo_callback3

./echo_callback_semaphore
./echo_callback_semaphore2

./echo_callback_coroutine
./echo_callback_coroutine2
./echo_callback_coroutine_eq
./echo_callback_coroutine_eq2
