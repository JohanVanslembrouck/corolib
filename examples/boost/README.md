# Using Boost ASIO with corolib

## Contents

* Folder clientserver0 does not use coroutines. It can be used to compare applications written without and with coroutines (see next points).

* Folder common defines eager start operations. The source code is used to build the corolib-boost library.

* Folders clientserver1, clientserver2, clientserver3 and clientserver4 use the corolib-boost library to build their applications.
  The examples use eager and lazy start tasks and eager start operations.

* Folder commonlso defines lazy start operations (lso). The source code is used to build the corolib-boostlso library.

* Folder clientserver1lso use the corolib-boostlso to build its applications.
  The examples use eager and lazy start tasks and lazy start operations (two combinations).

* Folder clientserver1x uses the corolib-boost and corolib-boostlso libraries to build its applications.
  The examples use eager and lazy start tasks and eager and lazy start operations (four combinations).

* Folder commonsync define operations that use the synchronous API. The source code is used to build the corolib-boostsync library.

* Folder clientserver1sync uses the corolib-boostsync library to build its applications.

* Folder various contains stand-alone applications. At this moment it contains only timer applications.
