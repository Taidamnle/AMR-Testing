cmake_minimum_required(VERSION 3.20)
project(akh70_host_tests C)
enable_testing()
add_executable(test_control test_control.c)
target_compile_features(test_control PRIVATE c_std_11)
target_include_directories(test_control PRIVATE . ../Core/Inc)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_control PRIVATE -Wall -Wextra -Werror)
endif()
foreach(scenario parser chart speed torque bench-torque gates stop release timeout current speed-trip torque-trip
        bench-init bench-replace bench-speed bench-disable-timeout
        fixture-trip accel-trip stale temperature drive-fault bus-off tx-stall uart-error invalid-frame
        tick-wrap tracking reverse torque-stop torque-stale torque-timeout profile console current-duration
        cold-speed repeat-speed checkpoint-fault duration-speed firmware-stop negative-iq can-detail-first can-detail-polled
        live-stop live-disconnect live-tracking live-feedback live-current terminal-torque
        ack-recovered ack-timeout ack-cancelled ack-repeat
        pair-speed pair-missing-1 pair-missing-2 pair-partial-tx pair-fixture pair-stale-1 pair-lag-2
        pair-hot-1 pair-partial-disable pair-missing-disable pair-reset-missing-ack pair-status
        id1-timed id1-only-connected id1-missing id1-no-ack id1-can-fault id1-stop id1-unexpected-motion
        id2-timed id2-only-connected id2-missing id2-no-ack id2-can-fault id2-stop id2-unexpected-motion
        both-timed both-stop both-can-fault both-missing-feedback both-60rpm both-id2-opposing both-id2-reverse
        can-reset-tec6 can-reset-no-rx can-reset-no-tx can-reset-no-ack can-reset-init can-reset-stop
        can-reset-new-error can-reset-rec can-reset-moving can-reset-hot can-reset-wrap can-reset-idle can-reset-warning)
    add_test(NAME ${scenario} COMMAND test_control ${scenario})
endforeach()
