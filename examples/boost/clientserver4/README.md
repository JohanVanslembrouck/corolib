# Two tier client-server application with ROS-like cancellable actions

(For the relationship between executables and source files, the reader is referred to CMakeLists.txt in this directory.)

'cs4-server' is action server application with 'cs4-client1' as its client application.

After building, launch the applications in the following order:

* 'cs4-server' or 'cs4-server2' or 'cs4-server-th' or 'cs4-server2-th'
* 'cs4-client1' (one or more instances)

This example has been inspired by actions in ROS (Robot Operating System):

- The client sends a goal to the action server.
- The action server sends a number of feedback messages to the client, indicating the progress of the action.
- Finally, the action server sends the result to the client.

In this example, the action server sends 10 feedback messages to the client, once every second,
followed by the result message (again after a delay of a second).

The client performs N actions and it waits for 5 or 20 seconds (alternatingly) for the action to complete.
In the case the client waits only 5 seconds (action not yet complete), the client sends a stop request to the action server to terminate the action.
In the case of 20 seconds, the action will have completed, the client stops the timer and it does not send a stop request.

Another source of inspiration is gRPC's [Server streaming RPC](https://grpc.io/docs/what-is-grpc/core-concepts/#server-streaming-rpc):
"A server-streaming RPC is similar to a unary RPC, except that the server returns a stream of messages in response to a client’s request.
After sending all its messages, the server’s status details (status code and optional status message) and optional trailing metadata are sent to the client.
This completes processing on the server side. The client completes once it has all the server’s messages."

See [hellostreamingserver](https://github.com/JohanVanslembrouck/corolib/tree/master/examples/grpc/cpp/hellostreamingworld)
for a gRPC server streaming RPC example.

cs4-server2 is a variant of cs4-server: waiting for the write action to finish is done using the when_any object that is used 
to wait for the timer to expire or for the read action to complete.

cs4-server-th and cs4-server2-th are variants of cs4-server and cs4-server2-th, respectively,
that use class TaskHolder instead of oneway_task.
