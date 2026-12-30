cmake_minimum_required(VERSION 3.14)

if (WIN32)
	set(OMNIORB_HOME C:/local2/vcpkg/installed/x64-windows)

	set(OMNIORB_INCLUDE_DIRS ${CMAKE_CURRENT_BINARY_DIR} ${OMNIORB_HOME}/include ${OMNIORB_HOME}/include/omniORB4)
	set(OMNIORB_LIBRARY_DIR ${OMNIORB_HOME}/lib ${OMNIORB_HOME}/bin)
elseif (UNIX)
	set(OMNIORB_HOME $ENV{HOME}/omniORB-4.3.5)
	
    set(OMNIORB_INCLUDE_DIRS ${CMAKE_CURRENT_BINARY_DIR} ${OMNIORB_HOME}/build/include ${OMNIORB_HOME}/include)
    set(OMNIORB_LIBRARY_DIR ${OMNIORB_HOME}/build/lib)
else()
    message("Unsupported operating system")
endif()

# omniidl -bcxx -Wba -Wbami echo_ami.idl

# IDL file
get_filename_component(idlfile "./echo_ami.idl" ABSOLUTE)

add_custom_command(
      OUTPUT echo_ami.hh echo_amiSK.cc echo_amiDynSK.cc
      COMMAND omniidl ARGS -bcxx -Wba -Wbami "${idlfile}"
      DEPENDS "${idlfile}")
     
SET(COROLIB_ROOT_DIR ../../..)

include_directories(${COROLIB_ROOT_DIR}/include)

include_directories(${OMNIORB_INCLUDE_DIRS})

link_directories(${OMNIORB_LIBRARY_DIR})

if (WIN32)
    set(OMNIORB_LIBRARIES PRIVATE omniDynamic430_rt omniORB430_rt omnithread43_rt)
elseif (UNIX)
    set(OMNIORB_LIBRARIES PRIVATE omniORB4 omniDynamic4 omnithread)
endif()

add_executable(echo_callback echo_callback.cc echo_amiSK.cc ../common/iorfile.cc)
target_link_libraries(echo_callback PRIVATE ${OMNIORB_LIBRARIES})

add_executable(echo_callback2 echo_callback2.cc echo_amiSK.cc ../common/iorfile.cc)
target_link_libraries(echo_callback2 PRIVATE ${OMNIORB_LIBRARIES})

add_executable(echo_callback3 echo_callback3.cc echo_amiSK.cc ../common/iorfile.cc)
target_link_libraries(echo_callback3 PRIVATE ${OMNIORB_LIBRARIES})

add_executable(echo_callback_semaphore echo_callback_semaphore.cc echo_amiSK.cc ../common/iorfile.cc)
target_link_libraries(echo_callback_semaphore PRIVATE ${OMNIORB_LIBRARIES})

add_executable(echo_callback_semaphore2 echo_callback_semaphore2.cc echo_amiSK.cc ../common/iorfile.cc)
target_link_libraries(echo_callback_semaphore2 PRIVATE ${OMNIORB_LIBRARIES})

add_executable(echo_callback_coroutine echo_callback_coroutine.cc echo_amiSK.cc ../common/iorfile.cc)
target_link_libraries(echo_callback_coroutine PRIVATE ${OMNIORB_LIBRARIES} corolib)

add_executable(echo_callback_coroutine2 echo_callback_coroutine2.cc echo_amiSK.cc ../common/iorfile.cc)
target_link_libraries(echo_callback_coroutine2 PRIVATE ${OMNIORB_LIBRARIES} corolib)

add_executable(echo_callback_coroutine_eq echo_callback_coroutine_eq.cc echo_amiSK.cc ../common/iorfile.cc)
target_link_libraries(echo_callback_coroutine_eq PRIVATE ${OMNIORB_LIBRARIES} corolib)

add_executable(echo_callback_coroutine_eq2 echo_callback_coroutine_eq2.cc echo_amiSK.cc ../common/iorfile.cc)
target_link_libraries(echo_callback_coroutine_eq2 PRIVATE ${OMNIORB_LIBRARIES} corolib)
