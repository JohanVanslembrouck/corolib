# Asynchronous echo clients and coroutine echo clients 

The asynchronous echo clients are echo_callback and echo_callback_semaphore.

The coroutin echo clients are echo_callback_coroutine and echo_callback_coroutine_eq.

This directory contains a subset of the applications in omniORB-4.3.5/src/examples/ami and adds
echo_callback_semaphore.cc and echo_callback_coroutine.cc.

It uses CMakeLists.txt instead of GNUmakefile to build the applications.
