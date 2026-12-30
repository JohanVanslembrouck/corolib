// AMI callback echo example. Use as a client to echo/eg2_impl
//
// Usage: echo_callback_coroutine_eq2
//        echo_callback_coroutine_eq2 <object reference>
//
// This is a variant of echo_callback_coroutine_eq.cc that invokes MESSAGE_COUNT
// asynchronous operations after each other before co_await-ing the result
// of these MESSAGE_COUNT operations using when_all.
//

#include <echo_ami.hh>

#include <iostream>
#include <fstream>

using namespace std;

#include "../common/iorfile.hh"

#include <corolib/commservice.h>
#include <corolib/async_task.h>
#include <corolib/async_operation.h>
#include <corolib/eventqueue.h>
#include <corolib/when_all.h>
#include <corolib/print.h>

using namespace corolib;

#include "runeventqueue.h"

EventQueueCompletionInfo eventQueueThr;

class Client;

class EchoHandler_i : public virtual POA_AMI_EchoHandler
{
public:
    inline EchoHandler_i(Client* client)
        : m_client(client)
    {}

    virtual ~EchoHandler_i() {}

    void echoString(const char* ami_return_val);
    void echoString_excep(Messaging::ExceptionHolder* excep_holder);

    // Added to the original implementation (see echo_callback.cc):
    int m_index;
private:
    Client* m_client;
};

void
EchoHandler_i::echoString_excep(Messaging::ExceptionHolder* excep_holder)
{
  try {
    excep_holder->raise_exception();
  }
  catch (CORBA::Exception& ex) {
    cout << "echoString exception: " << ex._name() << endl;
  }
}

// Default iterations.
const CORBA::ULong NR_ITERATIONS = 20;
const CORBA::ULong MESSAGE_COUNT = 4;

class Client : public CommService
{
public:
    Client(Echo_var& echoref)
        : m_echoref(echoref)
    {
    }

    async_operation<std::string> start_echoString(std::string& str)
    {
        int index = get_free_index();
        async_operation<std::string> ret{ this, index };
        start_echoString_impl(index, str);
        return ret;
    }

    void start_echoString_impl(int idx, std::string& str)
    {
        // Create an EchoHandler object to receive the callback
        PortableServer::Servant_var<EchoHandler_i> handler_svt = new EchoHandler_i(this);
        AMI_EchoHandler_var handler = handler_svt->_this();

        handler_svt->m_index = idx;
        m_echoref->sendc_echoString(handler, str.c_str());
    }

    std::string compose_string(CORBA::ULong i)
    {
        std::string str = "Hello async ";
        str += std::to_string(i);
        str += "!";
        return str;
    }

    async_task<void> mainflow()
    {
        for (CORBA::ULong i = 0; i < NR_ITERATIONS; i = i + MESSAGE_COUNT)
        {
            std::string str1 = compose_string(i);
            std::string str2 = compose_string(i + 1);
            std::string str3 = compose_string(i + 2);
            std::string str4 = compose_string(i + 3);
            async_operation<std::string> op1 = start_echoString(str1);
            async_operation<std::string> op2 = start_echoString(str2);
            async_operation<std::string> op3 = start_echoString(str3);
            async_operation<std::string> op4 = start_echoString(str4);
            when_all wa(op1, op2, op3, op4);
            co_await wa;
            std::string return_val1 = op1.get_result();
            std::string return_val2 = op2.get_result();
            std::string return_val3 = op3.get_result();
            std::string return_val4 = op4.get_result();
            cout << "mainflow(): return_val1 = " << return_val1 << endl;
            cout << "mainflow(): return_val2 = " << return_val2 << endl;
            cout << "mainflow(): return_val3 = " << return_val3 << endl;
            cout << "mainflow(): return_val4 = " << return_val4 << endl;
        }
        co_return;
    }

private:
    Echo_var& m_echoref;
};

// ---------------------------------------------------------------------  

void
EchoHandler_i::echoString(const char* ami_return_val)
{
    // Added to the original implementation (see echo_callback.cc):
    std::string str(ami_return_val);
    print(PRI5, "%p: EchoHandler_i::echoString(...): eventQueueThr.push(): m_index = %d\n", this, m_index);
    eventQueueThr.push(
        {
            m_index,
            [this, str](int index) {
                print(PRI5, "%p: EchoHandler_i::echoString(...): index = %d, str = %s\n", this, index, str.c_str());
                m_client->completionHandler<std::string>(index, str);
            }
        });
}

//////////////////////////////////////////////////////////////////////

int main(int argc, char** argv)
{
  set_print_level(0x01);        // Use 0x03 to follow the flow in corolib

  try {
    CORBA::ORB_var orb = CORBA::ORB_init(argc, argv);

    char* ior;
    std::string ior2 = readServerAddress("../echo/serverAddress.txt");
    if (ior2 != "")
        ior = (char*)ior2.c_str();
    else if (argc != 2) {
        cerr << "usage:  echo_callback2_coroutine <object reference>" << endl;
        return 1;
    }
    else
        ior = argv[1];

    // Get reference to Echo object
    CORBA::Object_var obj = orb->string_to_object(ior);
    Echo_var echoref = Echo::_narrow(obj);

    if (CORBA::is_nil(echoref)) {
      cerr << "Can't narrow reference to type Echo (or it was nil)." << endl;
      return 1;
    }

    // Resolve and activate the Root POA
    CORBA::Object_var poa_obj = orb->resolve_initial_references("RootPOA");
    PortableServer::POA_var poa = PortableServer::POA::_narrow(poa_obj);
    PortableServer::POAManager_var pman = poa->the_POAManager();
    pman->activate();

    Client client(echoref);
    async_task<void> t = client.mainflow();
    runEventQueue(eventQueueThr, NR_ITERATIONS);

    orb->destroy();
  }
  catch(CORBA::TRANSIENT&) {
    cerr << "Caught system exception TRANSIENT -- unable to contact the "
         << "server." << endl;
  }
  catch(CORBA::SystemException& ex) {
    cerr << "Caught a CORBA::" << ex._name() << endl;
  }
  catch(CORBA::Exception& ex) {
    cerr << "Caught CORBA::Exception: " << ex._name() << endl;
  }
  return 0;
}
